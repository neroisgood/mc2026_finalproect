// =============================================================
//  기말 프로젝트 : 모스부호 금고 (Morse Code Safe)
//  보드 : Arduino UNO (ATmega328P, 16MHz)
//
//  - SW1을 짧게/길게 누르거나, 손전등을 비춘 조도센서를 짧게/길게 가려
//    모스부호(점/선)로 숫자를 입력한다.
//  - SW3을 누르면 비밀번호와 비교해 맞으면 서보가 돌아 금고가 열린다.
//    3번 틀리면 30초 동안 입력을 잠근다.
//  - PC는 입력 상황을 실시간으로 보고, 원격 열기/잠그기, 비밀번호 변경,
//    숫자를 모스부호로 재생시키기를 할 수 있다.
//  - 가변저항으로 단위 시간(점 길이)을 조절한다.
//  - 초음파센서로 사람이 다가오고 떠나는 것을 감지하고, 금고가 열린 채
//    사람이 없으면 10초 뒤 자동으로 잠근다.
//  - DHT22로 금고 안 습도를 재서 60% 이상이면 릴레이로 환기 팬(DC 모터)을 켠다.
//
//  사용 기법 : PCINT 인터럽트(스위치), Timer2 CTC 인터럽트(부저),
//              Timer1 PWM(서보, Servo 라이브러리), ADC(가변저항, 조도센서),
//              펄스 폭 측정(초음파 pulseIn), 단선 통신(DHT22),
//              UART(PC 통신, 수신 인터럽트), EEPROM(비밀번호 저장)
// =============================================================
#include <Arduino.h>
#include <Adafruit_NeoPixel.h>
#include <Servo.h>
#include <EEPROM.h>
#include <DHT.h>
#include "protocol.h"

// ===================== 핀 =====================
const byte LED_N      = 4;
const int  LED[LED_N] = {2, 3, 4, 5};  // Active Low (LOW = 켜짐). 숫자 0~9는 4비트면 충분
const byte SW_KEY     = (1 << PB2);  // SW1 D10 : 모스 키
const byte SW_DEL     = (1 << PB3);  // SW2 D11 : 지우기
const byte SW_SEND    = (1 << PB4);  // SW3 D12 : 숫자 확정 후 PC로 전송
const int  POT_PIN    = A1;          // 가변저항 : 단위 시간
const int  LDR_PIN    = A3;          // 조도센서 GL5528 : 빛 모스 키 (밝을수록 큰 값, 가리면 누름)
const int  BUZZER_PIN = A2;          // 수동 부저 (PC2)
const int  RING_PIN   = A4;          // NeoPixel Data In
const int  RING_N     = 16;
const int  SERVO_PIN[2] = {A0, A5};  // SG90 두 개 Signal, 같은 동작 (전원은 외부 5V 어댑터)
const int  RELAY_PIN  = 6;           // 릴레이 IN (트리거 점퍼 H : HIGH = ON) -> 환기 팬
const int  DHT_PIN    = 7;           // DHT22 DATA
const int  ECHO_PIN   = 8;           // HC-SR04 Echo
const int  TRIG_PIN   = 13;          // HC-SR04 Trig

// ===================== 시간·범위 =====================
const unsigned long KEY_SETTLE   = 10;   // 키 채터링이 가라앉을 때까지 기다리는 시간
const unsigned long SW_STABLE    = 30;   // SW2/SW3 : 이만큼 조용했다가 눌려야 진짜 누름
const unsigned long RX_TIMEOUT   = 50;   // 패킷 도중 끊김 판정
const unsigned long POT_INTERVAL = 100;  // 가변저항 읽는 간격
const unsigned long LIGHT_INTERVAL = 10; // 조도센서 읽는 간격
const unsigned long LIGHT_REPORT_MS = 500; // EVT_LIGHT 보내는 간격
const int LIGHT_ON_DELTA  = 150;         // 기준(비춘 밝기)보다 이만큼 어두워지면 "누름"
const int LIGHT_OFF_DELTA = 80;          // 기준 - 이 값 위로 밝아지면 "뗌" (히스테리시스)
const unsigned long LIGHT_HOLD_MAX = 3000; // 이보다 오래 어두우면 손전등이 꺼진 것으로 보고 누름 취소
const unsigned long LIGHT_MUTE_MS = 1000;  // 서보가 멈춘 뒤에도 이만큼 빛 입력 무시 (문·걸쇠 그림자, 전원 흔들림)
const unsigned long FLASH_MS     = 300;  // 링 번쩍임 시간
const unsigned long INPUT_HOLD_MS = 10000; // 기호 사이를 이만큼 쉬면 입력 중인 숫자 취소
const int  UNIT_MIN = 50;                // 단위 시간 범위 (ms)
const int  UNIT_MAX = 400;
const int  UNIT_REPORT_STEP = 5;         // 이만큼 바뀌어야 EVT_UNIT 전송
const byte NUM_MAX  = 16;                // 숫자 버퍼 크기

// 초음파 (사람 접근 감지)
const unsigned long US_INTERVAL   = 100;   // 측정 간격
const unsigned long US_TIMEOUT_US = 6000;  // pulseIn 제한 (약 1m). loop가 오래 멈추지 않게
const int  NEAR_CM  = 50;                // 이보다 가까우면 "접근" 쪽
const int  FAR_CM   = 60;                // 이보다 멀거나 범위 밖이면 "떠남" 쪽 (히스테리시스)
const byte US_COUNT = 3;                 // 연속 이만큼 같아야 상태를 바꿈
const unsigned long AUTO_LOCK_MS = 10000;  // 열린 채 사람이 없으면 이 시간 뒤 자동 잠금

// 온습도 + 환기 팬
const unsigned long DHT_INTERVAL = 3000; // DHT22 읽는 간격 (읽는 동안 약 4ms 인터럽트가 막히므로 더 자주 읽지 않음)
const int  HUM_ON_X10  = 600;            // 습도 60.0% 이상이면 팬 켬
const int  HUM_OFF_X10 = 550;            // 55.0% 이하면 끔 (히스테리시스)
const unsigned long FAN_MIN_HOLD = 5000; // 자동 모드에서 한 번 바뀌면 최소 유지 시간 (릴레이 수명 보호)
const int  SENSOR_NONE = 0x7FFF;         // 아직 못 읽은 온도·습도
const unsigned long SENSOR_REPORT_MS = 1000;  // EVT_SENSOR 보내는 간격

// 금고
const int  LOCK_ANGLE  = 0;              // 잠김 : 걸쇠가 문을 막는 각도
const int  OPEN_ANGLE  = 90;             // 열림
const unsigned long SERVO_HOLD_MS = 600; // 서보가 다 돌 시간. 그 뒤 신호를 끊어 떨림 방지
const byte MAX_FAIL    = 3;              // 연속 실패 허용 횟수
const unsigned long LOCKOUT_MS = 30000;  // 입력 잠금 시간
const byte PW_MIN = 4, PW_MAX = 8;       // 비밀번호 자릿수
const char PW_DEFAULT[] = "1234";

// 부저 음 높이 (Timer2 분주 64 기준 OCR2A) : f = 250000 / (2 * (1 + OCR))
const byte TONE_KEY  = 124;              // 1000Hz : 키 누름, 재생
const byte TONE_HIGH = 62;               // 약 2000Hz : 열림
const byte TONE_LOW  = 249;              // 500Hz : 틀림

// 숫자 모스부호 : 점 = 0, 선 = 1, 첫 기호가 bit4
//                     0     1     2     3     4     5     6     7     8     9
const byte MORSE[10] = {0x1F, 0x0F, 0x07, 0x03, 0x01, 0x00, 0x10, 0x18, 0x1C, 0x1E};

// ===================== NeoPixel =====================
Adafruit_NeoPixel ring(RING_N, RING_PIN, NEO_GRBW + NEO_KHZ800);
const uint32_t C_DOT   = Adafruit_NeoPixel::Color(0, 40, 0, 0);   // 점 : 초록
const uint32_t C_DASH  = Adafruit_NeoPixel::Color(0, 0, 60, 0);   // 선 : 파랑
const uint32_t C_PRESS = Adafruit_NeoPixel::Color(40, 30, 0, 0);  // 누르는 중 : 노랑
const uint32_t C_OK    = Adafruit_NeoPixel::Color(0, 60, 0, 0);   // 숫자 성공
const uint32_t C_ERR   = Adafruit_NeoPixel::Color(60, 0, 0, 0);   // 오류 : 빨강
const uint32_t C_SEND  = Adafruit_NeoPixel::Color(0, 0, 0, 60);   // 잠김 : 흰색
const uint32_t C_UNIT  = Adafruit_NeoPixel::Color(30, 0, 40, 0);  // 속도 막대 : 보라
const unsigned long UNIT_SHOW_MS = 1000;  // 가변저항을 돌린 뒤 속도 막대를 보여 주는 시간
const uint32_t C_NEAR  = Adafruit_NeoPixel::Color(0, 40, 40, 0);  // 사람 접근 : 청록

// ===================== ISR과 loop가 함께 쓰는 변수 =====================
volatile byte sw_prev = 0xFF;            // 이전 PINB
volatile byte key_busy = 0;              // 키 에지가 들어와 아직 처리 안 함
volatile unsigned long key_first_ms = 0; // 이번 에지 묶음의 첫 에지 시각 (= 실제로 바뀐 시각)
volatile unsigned long key_last_ms  = 0; // 마지막 에지 시각 (채터링 끝 판정용)
volatile byte sw_flag = 0;               // SW2, SW3 눌림 깃발
volatile unsigned long del_chg_ms = 0, send_chg_ms = 0;  // SW2, SW3 마지막 변화 시각

// ===================== 입력 상태 =====================
const byte SRC_SWITCH = 1, SRC_LIGHT = 2;
bool key_pressed = false;        // 키(스위치 또는 빛)가 눌린 상태
byte key_src = 0;                // 지금 누르고 있는 입력 장치
bool sw_down = false;            // 채터링을 거른 SW1 상태
bool light_enabled = true;       // 조도센서 입력 사용
bool light_down = false;         // 센서가 가려진(어두운) 상태 = 누름
int  light_value = 0;            // 조도 ADC 값
long light_base = 0;             // 손전등을 비춘 밝기 기준값 (x16 고정소수점)
unsigned long light_down_ms = 0; // 가려지기 시작한 시각
bool key_blocked = false;        // 재생 중에 누른 키는 무시
unsigned long key_press_ms = 0;
unsigned long last_release_ms = 0;
int  in_unit = 150;              // 숫자 하나를 입력하는 동안 고정한 단위 시간
                                 // (입력 도중 가변저항을 돌려도 점/선 판정이 흔들리지 않게)
byte sym_bits = 0;               // 지금까지 입력한 기호 (마지막 기호가 bit0)
byte sym_count = 0;              // 지금까지 입력한 기호 수 (0~4)
char num_buf[NUM_MAX];           // 해석한 숫자들 (ASCII)
byte num_len = 0;

// ===================== 설정 =====================
int  unit = 150;                 // 단위 시간 (점 길이, ms)
bool unit_from_pot = true;       // true = 가변저항, false = PC가 정한 값
int  pot_value = 0;
int  unit_reported = -1;
bool sound_on = true;

// ===================== 재생 상태 =====================
bool playing = false;
byte play_buf[DATA_MAX];         // 재생할 숫자 (0~9)
byte play_len = 0, play_idx = 0, play_sym = 0;
bool play_tone = false;          // true = 소리 내는 중, false = 쉬는 중
unsigned long play_t0 = 0, play_wait = 0;

// ===================== 금고 =====================
Servo latch[2];                  // A0, A5 서보 (같이 움직임)
byte safe_state = SAFE_CLOSED;
byte fail_count = 0;
unsigned long lockout_t0 = 0;
char password[PW_MAX];
byte pw_len = 0;
bool servo_moving = false;
unsigned long servo_t0 = 0;
bool beeping = false;
unsigned long beep_t0 = 0, beep_ms = 0;

// ===================== 초음파 =====================
int  dist_cm = 0;                // 마지막으로 잰 거리 (0 = 범위 밖)
bool person_near = false;        // 사람이 가까이 있음
byte near_cnt = 0, far_cnt = 0;  // 가까움 / 멂이 연속으로 나온 횟수
unsigned long left_ms = 0;       // 사람이 떠난 시각 (자동 잠금 기준)

// ===================== 온습도 + 환기 팬 =====================
DHT dht(DHT_PIN, DHT22);
int  temp_x10 = SENSOR_NONE;     // 온도 x10 (℃, 부호 있음)
int  hum_x10  = SENSOR_NONE;     // 습도 x10 (%)
byte fan_mode = FAN_AUTO;        // 0 자동, 1 강제 켬, 2 강제 끔
bool fan_on = false;
unsigned long fan_chg_ms = 0;    // 팬이 마지막으로 바뀐 시각
bool sensor_dirty = false;       // 팬·접근이 바뀜 -> EVT_SENSOR를 바로 보냄

// ===================== 속도 막대 =====================
bool unit_showing = false;
unsigned long unit_show_t0 = 0;

// ===================== 링 번쩍임 =====================
bool flashing = false;
unsigned long flash_t0 = 0;

// ===================== UART 수신 FSM =====================
byte rx_state = 0;               // 0 STX 대기, 1 CMD, 2 LEN, 3 DATA, 4 ETX 대기
byte rx_cmd = 0, rx_len = 0, rx_idx = 0;
byte rx_data[DATA_MAX];
unsigned long rx_last_ms = 0;

// =============================================================
//  LED (Active Low) : led_write(~value)로 부른다
// =============================================================
void led_write(byte value) {
  for (byte i = 0; i < LED_N; i++) digitalWrite(LED[i], (value >> i) & 1);
}

// =============================================================
//  부저 : Timer2 CTC 모드, 비교 일치마다 A2를 토글
//  16MHz / 64 / (1 + 124) = 2000Hz 토글 -> 1000Hz 소리
// =============================================================
void buzzer_init() {
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
  TCCR2A = (1 << WGM21);   // CTC 모드 (TOP = OCR2A)
  TCCR2B = 0;              // 클럭 정지 = 소리 끔
  OCR2A  = TONE_KEY;
  TIMSK2 = (1 << OCIE2A);  // 비교 일치 인터럽트 허용
}

void buzzer(bool on, byte tone = TONE_KEY) {
  if (on && sound_on) {
    OCR2A  = tone;
    TCNT2  = 0;
    TCCR2B = (1 << CS22);  // Timer2 분주 64로 시작
  } else {
    TCCR2B = 0;            // 정지
    TIFR2  = (1 << OCF2A); // 남아 있는 비교 일치 플래그 지움
    PORTC &= ~(1 << PC2);  // 핀을 LOW로
  }
}

ISR(TIMER2_COMPA_vect) {
  PINC = (1 << PC2);       // PIN 레지스터에 1을 쓰면 출력이 토글된다 (한 번에 처리)
}

// =============================================================
//  PCINT0 : SW1~SW3 (PB2~PB4). 누를 때와 뗄 때 모두 불린다.
//  ISR은 시각과 깃발만 기록하고, 판단은 loop에서 한다.
// =============================================================
ISR(PCINT0_vect) {
  byte now = PINB;
  byte change = sw_prev ^ now;   // 바뀐 핀
  byte fall = sw_prev & ~now;    // 1 -> 0 (눌린 순간)
  sw_prev = now;
  unsigned long t = millis();

  // SW1 : 누른 시간을 재야 하므로 누름·뗌 모두 기록
  if (change & SW_KEY) {
    if (!key_busy) { key_first_ms = t; key_busy = 1; }
    key_last_ms = t;
  }
  // SW2, SW3 : 30ms 이상 조용하다가 떨어진 것만 누름으로 인정 (뗄 때 튀는 것 무시)
  if (change & SW_DEL) {
    if ((fall & SW_DEL) && t - del_chg_ms >= SW_STABLE) sw_flag |= SW_DEL;
    del_chg_ms = t;
  }
  if (change & SW_SEND) {
    if ((fall & SW_SEND) && t - send_chg_ms >= SW_STABLE) sw_flag |= SW_SEND;
    send_chg_ms = t;
  }
}

// =============================================================
//  패킷 송신
// =============================================================
void send_packet(byte cmd, const byte *data, byte len) {
  Serial.write(STX);
  Serial.write(cmd);
  Serial.write(len);
  for (byte i = 0; i < len; i++) Serial.write(data[i]);
  Serial.write(ETX);
}

void send_ack(byte cmd) { send_packet(RSP_ACK, &cmd, 1); }

void send_nak(byte cmd, byte err) {
  byte d[2] = {cmd, err};
  send_packet(RSP_NAK, d, 2);
}

void send_event2(byte evt, byte a, byte b) {
  byte d[2] = {a, b};
  send_packet(evt, d, 2);
}

// EVT_INPUT : [기호 수, 기호 비트, 숫자들...]
void send_input() {
  byte d[2 + NUM_MAX];
  d[0] = sym_count;
  d[1] = sym_bits;
  for (byte i = 0; i < num_len; i++) d[2 + i] = num_buf[i];
  send_packet(EVT_INPUT, d, 2 + num_len);
}

// STATUS : [상태, 단위시간 상위, 하위, 출처, 소리, 빛 입력, 금고, 실패 수,
//           팬 모드, 팬, 접근, 기호 수, 기호 비트, 숫자들...]
void send_status() {
  byte d[13 + NUM_MAX];
  byte state = 0;                          // 0 대기
  if (sym_count > 0) state = 1;            // 1 입력 중
  if (playing) state = 2;                  // 2 재생 중
  d[0] = state;
  d[1] = unit >> 8;
  d[2] = unit & 0xFF;
  d[3] = unit_from_pot ? 1 : 0;            // 0 PC, 1 가변저항
  d[4] = sound_on ? 1 : 0;
  d[5] = light_enabled ? 1 : 0;
  d[6] = safe_state;
  d[7] = fail_count;
  d[8] = fan_mode;
  d[9] = fan_on ? 1 : 0;
  d[10] = person_near ? 1 : 0;
  d[11] = sym_count;
  d[12] = sym_bits;
  for (byte i = 0; i < num_len; i++) d[13 + i] = num_buf[i];
  send_packet(RSP_STATUS, d, 13 + num_len);
}

// EVT_SAFE : [사건, 실패 수, 원인]
void send_safe(byte event, byte cause) {
  byte d[3] = {event, fail_count, cause};
  send_packet(EVT_SAFE, d, 3);
}

void send_unit() {
  byte d[4] = {(byte)(unit >> 8), (byte)unit, (byte)(pot_value >> 8), (byte)pot_value};
  send_packet(EVT_UNIT, d, 4);
  unit_reported = unit;
}

// EVT_SENSOR : [거리 cm(2), 온도x10(2), 습도x10(2), 팬, 접근]
void send_sensor() {
  byte d[8] = {(byte)(dist_cm >> 8), (byte)dist_cm,
               (byte)(temp_x10 >> 8), (byte)temp_x10,
               (byte)(hum_x10 >> 8), (byte)hum_x10,
               (byte)(fan_on ? 1 : 0), (byte)(person_near ? 1 : 0)};
  send_packet(EVT_SENSOR, d, 8);
}

// =============================================================
//  NeoPixel 표시
// =============================================================
// 입력 중인 기호를 0번부터 표시 (점 초록, 선 파랑, 누르는 중 노랑)
void ring_show_input() {
  if (flashing || playing || safe_state == SAFE_LOCKOUT) return;
  ring.clear();
  for (byte i = 0; i < sym_count; i++) {
    byte s = (sym_bits >> (sym_count - 1 - i)) & 1;
    ring.setPixelColor(i, s ? C_DASH : C_DOT);
  }
  if (key_pressed && !key_blocked && sym_count < 5) ring.setPixelColor(sym_count, C_PRESS);
  if (unit_showing) {                          // 8~15번 : 단위 시간 막대 (길수록 느림)
    int n = 1 + (long)(unit - UNIT_MIN) * 7 / (UNIT_MAX - UNIT_MIN);
    for (int i = 0; i < n; i++) ring.setPixelColor(8 + i, C_UNIT);
  }
  ring.show();
}

void ring_flash(uint32_t color) {
  flashing = true;
  flash_t0 = millis();
  ring.fill(color);
  ring.show();
}

void flash_task() {
  if (flashing && millis() - flash_t0 >= FLASH_MS) {
    flashing = false;
    ring_show_input();
  }
}

// =============================================================
//  알림음 : 정해진 시간만 울리고 끈다 (millis, 논블로킹)
// =============================================================
void beep(byte tone, unsigned long ms) {
  buzzer(true, tone);
  beeping = true;
  beep_t0 = millis();
  beep_ms = ms;
}

void beep_task() {
  if (!beeping || millis() - beep_t0 < beep_ms) return;
  beeping = false;
  if (!(key_pressed && !key_blocked) && !play_tone) buzzer(false);
}

// =============================================================
//  서보 : 각도를 쓰고 600ms 뒤 신호를 끊는다
//  (NeoPixel show()가 인터럽트를 막아 서보 펄스가 흔들리는 것을 피함)
// =============================================================
void servo_move(int angle) {
  for (byte i = 0; i < 2; i++) {
    latch[i].write(angle);     // attach 전에 써 두면 처음부터 이 각도로 간다
    latch[i].attach(SERVO_PIN[i]);
  }
  servo_moving = true;
  servo_t0 = millis();
}

void servo_task() {
  if (servo_moving && millis() - servo_t0 >= SERVO_HOLD_MS) {
    for (byte i = 0; i < 2; i++) latch[i].detach();
    servo_moving = false;
  }
}

// =============================================================
//  비밀번호 (EEPROM 0번 = 길이, 1~8번 = 숫자 ASCII)
// =============================================================
bool password_valid(const char *pw, byte len) {
  if (len < PW_MIN || len > PW_MAX) return false;
  for (byte i = 0; i < len; i++) if (pw[i] < '0' || pw[i] > '9') return false;
  return true;
}

void password_save(const char *pw, byte len) {
  pw_len = len;
  EEPROM.update(0, len);
  for (byte i = 0; i < len; i++) {
    password[i] = pw[i];
    EEPROM.update(1 + i, pw[i]);
  }
}

void password_load() {
  byte len = EEPROM.read(0);
  char pw[PW_MAX];
  if (len >= PW_MIN && len <= PW_MAX) {
    for (byte i = 0; i < len; i++) pw[i] = EEPROM.read(1 + i);
  }
  if (password_valid(pw, len)) {
    pw_len = len;
    for (byte i = 0; i < len; i++) password[i] = pw[i];
  } else {
    password_save(PW_DEFAULT, sizeof(PW_DEFAULT) - 1);   // 처음 쓰는 보드 : 1234
  }
}

// =============================================================
//  금고
// =============================================================
void clear_input() {
  sym_bits = 0;
  sym_count = 0;
  num_len = 0;
  led_write(~0);
  send_input();
}

void safe_open(byte cause) {
  safe_state = SAFE_OPENED;
  fail_count = 0;
  left_ms = millis();                 // 자동 잠금 10초는 연 순간부터 센다 (열자마자 잠기지 않게)
  servo_move(OPEN_ANGLE);
  send_safe(SE_OPEN, cause);
  ring_flash(C_OK);
  beep(TONE_HIGH, 300);
}

void safe_close(byte cause) {
  safe_state = SAFE_CLOSED;
  servo_move(LOCK_ANGLE);
  send_safe(SE_CLOSE, cause);
  ring_flash(C_SEND);
  beep(TONE_KEY, 150);
}

// SW3 : 입력한 숫자를 비밀번호와 비교
void safe_try() {
  bool ok = (num_len == pw_len);
  for (byte i = 0; ok && i < num_len; i++) if (num_buf[i] != password[i]) ok = false;
  clear_input();

  if (ok) {
    safe_open(BY_SWITCH);
    return;
  }
  fail_count++;
  if (fail_count >= MAX_FAIL) {           // 3번 틀림 -> 30초 입력 잠금
    safe_state = SAFE_LOCKOUT;
    lockout_t0 = millis();
    flashing = false;
    send_safe(SE_LOCKOUT, BY_SWITCH);
  } else {
    send_safe(SE_WRONG, BY_SWITCH);
    ring_flash(C_ERR);
  }
  beep(TONE_LOW, 600);
}

// 입력 잠금 중 : 링을 빨갛게 깜빡이고 30초 뒤 풀기
void lockout_task() {
  if (safe_state != SAFE_LOCKOUT) return;
  unsigned long t = millis() - lockout_t0;
  if (t >= LOCKOUT_MS) {
    safe_state = SAFE_CLOSED;
    fail_count = 0;
    send_safe(SE_UNLOCKOUT, BY_TIME);
    ring_show_input();
    return;
  }
  static bool on = false;
  bool now_on = (t / 500) % 2 == 0;
  if (now_on != on) {
    on = now_on;
    if (on) ring.fill(C_ERR); else ring.clear();
    ring.show();
  }
}

// =============================================================
//  모스 입력 처리
// =============================================================
void show_last_digit() {
  if (num_len > 0) led_write(~(byte)(num_buf[num_len - 1] - '0'));
  else             led_write(~0);   // 모두 끔
}

// 기호 5개를 숫자로 해석
void decode_symbols() {
  byte code = sym_bits;
  sym_bits = 0;
  sym_count = 0;

  int digit = -1;
  for (int i = 0; i < 10; i++) {
    if (MORSE[i] == code) { digit = i; break; }
  }

  if (digit < 0) {                       // 숫자 모스부호에 없는 조합
    send_event2(EVT_ERROR, IN_ERR_PATTERN, code);
    ring_flash(C_ERR);
  } else if (num_len >= NUM_MAX) {       // 버퍼 가득 참
    send_event2(EVT_ERROR, IN_ERR_FULL, code);
    ring_flash(C_ERR);
  } else {
    num_buf[num_len++] = '0' + digit;
    send_event2(EVT_DIGIT, digit, code);
    show_last_digit();
    ring_flash(C_OK);
  }
  send_input();
}

void add_symbol(byte s) {
  sym_bits = (sym_bits << 1) | s;
  sym_count++;
  if (sym_count == 5) {
    decode_symbols();
  } else {
    send_input();
    ring_show_input();
  }
}

// 키 누름 / 뗌 : SW1과 조도센서가 함께 쓴다. 한 장치가 누르는 동안 다른 장치는 무시.
void key_press(byte src, unsigned long t) {
  if (key_pressed) return;
  key_pressed = true;
  key_src = src;
  key_press_ms = t;
  key_blocked = playing || safe_state == SAFE_LOCKOUT;  // 재생 중, 입력 잠금 중에는 무시
  if (!key_blocked) {
    if (sym_count == 0) in_unit = unit;  // 새 숫자의 첫 기호 : 이때 단위 시간을 고정
    buzzer(true);
    ring_show_input();
  }
}

void key_release(byte src, unsigned long t) {
  if (!key_pressed || key_src != src) return;
  key_pressed = false;
  if (key_blocked) { key_blocked = false; return; }
  buzzer(false);
  unsigned long dur = t - key_press_ms;
  last_release_ms = t;
  add_symbol(dur >= 2UL * in_unit ? 1 : 0);  // 2단위 이상이면 선, 아니면 점
}

// SW1 : ISR이 기록한 에지를 채터링이 가라앉은 뒤 판단
void key_task() {
  noInterrupts();
  bool ready = key_busy && (millis() - key_last_ms >= KEY_SETTLE);
  unsigned long t = key_first_ms;
  if (ready) key_busy = 0;
  interrupts();
  if (!ready) return;

  bool down = !(PINB & SW_KEY);           // 풀업이라 누르면 LOW
  if (down && !sw_down)      { sw_down = true;  key_press(SRC_SWITCH, t); }
  else if (!down && sw_down) { sw_down = false; key_release(SRC_SWITCH, t); }
}

// 빛으로 누르던 것을 기호 없이 끝냄 (손전등이 꺼짐, PC가 빛 입력을 끔)
void light_cancel() {
  light_down = false;
  if (key_pressed && key_src == SRC_LIGHT) {
    key_pressed = false;
    key_blocked = false;
    buzzer(false);
    ring_show_input();
  }
}

// 조도센서 : 손전등을 비춘 상태가 기본. 10ms마다 읽어 센서를 가리는(어두워지는) 동안을
// 키를 누른 것으로 쓴다.
void light_task() {
  static unsigned long t0 = 0, report_t0 = 0;
  unsigned long now = millis();
  if (now - t0 < LIGHT_INTERVAL) return;
  t0 = now;

  light_value = analogRead(LDR_PIN);
  int base = light_base / 16;

  bool changed = false;
  // 서보가 도는 동안과 멈춘 뒤 1초 : 문·걸쇠가 움직여 빛이 바뀌므로 입력으로 보지 않는다.
  // 누르던 것은 기호 없이 취소하고, 기준값을 지금 밝기에 바로 맞춰 끝난 뒤 새 밝기에서 시작한다.
  bool muted = servo_moving || now - servo_t0 < SERVO_HOLD_MS + LIGHT_MUTE_MS;
  if (light_enabled && muted) {
    if (light_down) { light_cancel(); changed = true; }
    light_base = (long)light_value * 16;
    base = light_value;
  } else if (light_enabled) {
    if (!light_down) {
      light_base += (light_value - base) / 4;  // 가리지 않을 때만 기준이 천천히 따라감 (1/64씩)
      if (light_value < base - LIGHT_ON_DELTA) {   // 어두워짐 -> 누름
        light_down = true;
        light_down_ms = now;
        changed = true;
        key_press(SRC_LIGHT, now);
      }
    } else if (light_value > base - LIGHT_OFF_DELTA) {  // 다시 밝아짐 -> 뗌
      light_down = false;
      changed = true;
      key_release(SRC_LIGHT, now);
    } else if (now - light_down_ms >= LIGHT_HOLD_MAX) {
      // 너무 오래 어두움 : 손전등이 꺼졌거나 치운 것. 기호 없이 끝내고 지금 밝기를 새 기준으로
      light_cancel();
      light_base = (long)light_value * 16;
      changed = true;
    }
  }

  // 0.5초마다, 그리고 가리거나 뗀 순간 바로 PC로 조도 값 보고
  if (changed || now - report_t0 >= LIGHT_REPORT_MS) {
    report_t0 = now;
    byte d[5] = {(byte)(light_value >> 8), (byte)light_value,
                 (byte)(base >> 8), (byte)base, (byte)light_down};
    send_packet(EVT_LIGHT, d, 5);
  }
}

// 기호를 넣다가 10초 동안 아무것도 안 하면 취소
void input_timeout_task() {
  if (sym_count == 0 || key_pressed) return;
  if (millis() - last_release_ms < INPUT_HOLD_MS) return;
  byte code = sym_bits;
  sym_bits = 0;
  sym_count = 0;
  send_event2(EVT_ERROR, IN_ERR_TIMEOUT, code);
  send_input();
  ring_flash(C_ERR);
}

// SW2 지우기, SW3 전송
void sw_task() {
  noInterrupts();
  byte f = sw_flag;
  sw_flag = 0;
  interrupts();
  if (safe_state == SAFE_LOCKOUT) return;   // 입력 잠금 중에는 무시

  if (f & SW_DEL) {
    if (sym_count > 0) { sym_bits = 0; sym_count = 0; }  // 입력 중인 기호 취소
    else if (num_len > 0) num_len--;                      // 마지막 숫자 하나 지움
    show_last_digit();
    send_input();
    ring_show_input();
  }
  if (f & SW_SEND) {
    if (safe_state == SAFE_OPENED) {        // 열려 있으면 SW3 = 잠그기
      clear_input();
      safe_close(BY_SWITCH);
    } else if (num_len == 0) {
      send_event2(EVT_ERROR, IN_ERR_EMPTY, 0);
      ring_flash(C_ERR);
    } else {
      safe_try();                           // 비밀번호 확인
    }
  }
}

// =============================================================
//  가변저항 (ADC) : 단위 시간 50~400ms
// =============================================================
void pot_task() {
  static unsigned long t0 = 0;
  if (millis() - t0 < POT_INTERVAL) return;
  t0 = millis();

  pot_value = analogRead(POT_PIN);
  if (!unit_from_pot) return;
  unit = UNIT_MIN + (long)pot_value * (UNIT_MAX - UNIT_MIN) / 1023;
  if (unit_reported < 0 || abs(unit - unit_reported) >= UNIT_REPORT_STEP) {
    send_unit();
    if (sym_count > 0) last_release_ms = millis();  // 돌리는 동안은 입력 시간 초과를 미룸
    unit_showing = true;
    unit_show_t0 = millis();
    ring_show_input();
  }
}

// 속도 막대를 1초 뒤 지운다
void unit_show_task() {
  if (unit_showing && millis() - unit_show_t0 >= UNIT_SHOW_MS) {
    unit_showing = false;
    ring_show_input();
  }
}

// =============================================================
//  초음파 HC-SR04 : 100ms마다 거리 측정, 사람 접근 / 떠남 판단
//  거리 = 왕복 시간(us) / 58. 6ms 안에 Echo가 안 오면 0 (범위 밖)
// =============================================================
// 아무 입력도 없이 닫혀 있는 대기 상태인가
bool is_idle() {
  return safe_state == SAFE_CLOSED && sym_count == 0 && num_len == 0
         && !playing && !key_pressed && !flashing;
}

void ultrasonic_task() {
  static unsigned long t0 = 0;
  if (millis() - t0 < US_INTERVAL) return;
  t0 = millis();

  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);          // 10us 펄스로 측정 시작
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  unsigned long t = pulseIn(ECHO_PIN, HIGH, US_TIMEOUT_US);  // 최대 6ms만 기다림
  dist_cm = t / 58;

  if (dist_cm > 0 && dist_cm < NEAR_CM) {          // 가까움
    far_cnt = 0;
    if (near_cnt < US_COUNT) near_cnt++;
  } else if (dist_cm == 0 || dist_cm > FAR_CM) {   // 멂 또는 범위 밖
    near_cnt = 0;
    if (far_cnt < US_COUNT) far_cnt++;
  } else {                                         // 50~60cm : 지금 상태 유지
    near_cnt = 0;
    far_cnt = 0;
  }

  if (!person_near && near_cnt >= US_COUNT) {      // 접근
    person_near = true;
    sensor_dirty = true;
    send_safe(SE_APPROACH, BY_SENSOR);
    if (is_idle()) ring_flash(C_NEAR);             // 대기 중이면 링을 청록으로 번쩍
  } else if (person_near && far_cnt >= US_COUNT) { // 떠남
    person_near = false;
    sensor_dirty = true;
    left_ms = millis();
    send_safe(SE_LEAVE, BY_SENSOR);
  }
}

// 금고가 열린 채 사람이 없으면 10초 뒤 자동 잠금
void autolock_task() {
  if (safe_state != SAFE_OPENED || person_near) return;
  if (millis() - left_ms < AUTO_LOCK_MS) return;
  clear_input();
  safe_close(BY_SENSOR);
}

// =============================================================
//  DHT22 + 릴레이 : 금고 안 습도가 높으면 환기 팬을 켠다
// =============================================================
void dht_task() {
  static unsigned long t0 = 0;
  if (millis() - t0 < DHT_INTERVAL) return;
  t0 = millis();

  float h = dht.readHumidity();          // 여기서 실제로 읽음 (약 4ms 인터럽트 막힘)
  float c = dht.readTemperature();       // 방금 읽은 값을 돌려줌 (라이브러리가 2초 안 재측정 안 함)
  if (!isnan(h)) hum_x10  = (int)lround(h * 10);   // 못 읽으면 이전 값 유지
  if (!isnan(c)) temp_x10 = (int)lround(c * 10);
}

void fan_set(bool on) {
  fan_on = on;
  fan_chg_ms = millis();
  digitalWrite(RELAY_PIN, on ? HIGH : LOW);
  sensor_dirty = true;
}

void fan_task() {
  bool want = fan_on;
  if (fan_mode == FAN_FORCE_ON)       want = true;
  else if (fan_mode == FAN_FORCE_OFF) want = false;
  else if (hum_x10 == SENSOR_NONE)    want = false;    // 자동인데 습도를 모르면 끔
  else if (hum_x10 >= HUM_ON_X10)     want = true;
  else if (hum_x10 <= HUM_OFF_X10)    want = false;    // 55~60% 사이는 지금 상태 유지

  if (want == fan_on) return;
  if (fan_mode == FAN_AUTO && millis() - fan_chg_ms < FAN_MIN_HOLD) return;  // 자동 : 최소 5초 유지
  fan_set(want);
}

// 1초마다, 그리고 팬이나 접근 상태가 바뀌면 바로 EVT_SENSOR
void sensor_report_task() {
  static unsigned long t0 = 0;
  if (!sensor_dirty && millis() - t0 < SENSOR_REPORT_MS) return;
  t0 = millis();
  sensor_dirty = false;
  send_sensor();
}

// =============================================================
//  재생 : 점 1단위, 선 3단위, 기호 사이 1단위, 숫자 사이 3단위
// =============================================================
void play_begin_symbol() {
  byte d = play_buf[play_idx];
  byte s = (MORSE[d] >> (4 - play_sym)) & 1;
  play_tone = true;
  play_t0 = millis();
  play_wait = s ? 3UL * unit : (unsigned long)unit;
  buzzer(true);
  led_write(~d);
  ring.clear();
  ring.setPixelColor(play_sym, s ? C_DASH : C_DOT);
  ring.show();
}

void play_end(byte reason) {
  playing = false;
  buzzer(false);
  send_packet(EVT_PLAY_DONE, &reason, 1);
  show_last_digit();
  ring_show_input();
}

void play_start(const byte *digits, byte n) {
  for (byte i = 0; i < n; i++) play_buf[i] = digits[i] - '0';
  play_len = n;
  play_idx = 0;
  play_sym = 0;
  playing = true;
  flashing = false;
  if (key_pressed) key_blocked = true;     // 누르고 있던 키는 무시
  if (sym_count > 0) {                     // 입력 중이던 기호는 취소
    sym_bits = 0;
    sym_count = 0;
    send_input();
  }
  play_begin_symbol();
}

void play_task() {
  if (!playing) return;
  if (millis() - play_t0 < play_wait) return;

  if (play_tone) {                          // 소리 끝 -> 쉬기
    buzzer(false);
    ring.clear();
    ring.show();
    play_tone = false;
    play_t0 = millis();
    play_sym++;
    if (play_sym < 5) {
      play_wait = unit;                     // 기호 사이
    } else {
      play_sym = 0;
      play_idx++;
      if (play_idx >= play_len) { play_end(0); return; }
      play_wait = 3UL * unit;               // 숫자 사이
    }
  } else {
    play_begin_symbol();                    // 쉬기 끝 -> 다음 기호
  }
}

// =============================================================
//  명령 처리 : 검사 -> 응답 -> 실행. 잘못된 명령은 NAK만 보내고 상태는 그대로.
// =============================================================
void handle_packet() {
  switch (rx_cmd) {
    case PING:
      if (rx_len != 0) { send_nak(rx_cmd, ERR_LEN); return; }
      send_ack(rx_cmd);
      break;

    case GET_STATUS:
      if (rx_len != 0) { send_nak(rx_cmd, ERR_LEN); return; }
      send_status();
      break;

    case PLAY:
      if (rx_len < 1) { send_nak(rx_cmd, ERR_LEN); return; }
      for (byte i = 0; i < rx_len; i++) {
        if (rx_data[i] < '0' || rx_data[i] > '9') { send_nak(rx_cmd, ERR_RANGE); return; }
      }
      if (playing) { send_nak(rx_cmd, ERR_BUSY); return; }
      send_ack(rx_cmd);
      play_start(rx_data, rx_len);
      break;

    case STOP:
      if (rx_len != 0) { send_nak(rx_cmd, ERR_LEN); return; }
      send_ack(rx_cmd);
      if (playing) play_end(1);
      break;

    case SET_UNIT: {
      if (rx_len != 2) { send_nak(rx_cmd, ERR_LEN); return; }
      int v = (rx_data[0] << 8) | rx_data[1];
      if (v != 0 && (v < UNIT_MIN || v > UNIT_MAX)) { send_nak(rx_cmd, ERR_RANGE); return; }
      send_ack(rx_cmd);
      if (v == 0) { unit_from_pot = true; unit_reported = -1; }  // 다음 ADC 읽기에서 EVT_UNIT
      else        { unit_from_pot = false; unit = v; }
      break;
    }

    case SET_SOUND:
      if (rx_len != 1) { send_nak(rx_cmd, ERR_LEN); return; }
      if (rx_data[0] > 1) { send_nak(rx_cmd, ERR_RANGE); return; }
      send_ack(rx_cmd);
      sound_on = rx_data[0];
      if (!sound_on) buzzer(false);
      break;

    case SET_LIGHT:
      if (rx_len != 1) { send_nak(rx_cmd, ERR_LEN); return; }
      if (rx_data[0] > 1) { send_nak(rx_cmd, ERR_RANGE); return; }
      send_ack(rx_cmd);
      light_enabled = rx_data[0];
      if (!light_enabled && light_down) light_cancel();   // 빛으로 누르던 중이면 입력 없이 끝냄
      break;

    case SET_FAN:
      if (rx_len != 1) { send_nak(rx_cmd, ERR_LEN); return; }
      if (rx_data[0] > 2) { send_nak(rx_cmd, ERR_RANGE); return; }
      send_ack(rx_cmd);
      fan_mode = rx_data[0];
      sensor_dirty = true;
      fan_task();                           // 강제 켬/끔은 바로 반영
      break;

    case CLEAR:
      if (rx_len != 0) { send_nak(rx_cmd, ERR_LEN); return; }
      send_ack(rx_cmd);
      sym_bits = 0;
      sym_count = 0;
      num_len = 0;
      led_write(~0);
      send_input();
      ring_show_input();
      break;

    case SAFE_OPEN:
      if (rx_len != 0) { send_nak(rx_cmd, ERR_LEN); return; }
      send_ack(rx_cmd);
      safe_open(BY_PC);                     // 입력 잠금 중이어도 관리자(PC)는 열 수 있음
      break;

    case SAFE_LOCK:
      if (rx_len != 0) { send_nak(rx_cmd, ERR_LEN); return; }
      send_ack(rx_cmd);
      fail_count = 0;
      safe_close(BY_PC);
      ring_show_input();
      break;

    case SET_PASSWORD:
      if (rx_len < PW_MIN || rx_len > PW_MAX) { send_nak(rx_cmd, ERR_LEN); return; }
      if (!password_valid((const char *)rx_data, rx_len)) { send_nak(rx_cmd, ERR_RANGE); return; }
      send_ack(rx_cmd);
      password_save((const char *)rx_data, rx_len);
      send_safe(SE_PASSWORD, BY_PC);
      break;

    default:
      send_nak(rx_cmd, ERR_CMD);
      break;
  }
}

// =============================================================
//  UART 수신 FSM (한 바이트씩)
// =============================================================
void rx_task() {
  // 패킷 도중 50ms 이상 끊기면 버리고 처음부터
  if (rx_state != 0 && millis() - rx_last_ms > RX_TIMEOUT) {
    send_nak(rx_cmd, ERR_FRAME);
    rx_state = 0;
  }

  while (Serial.available() > 0) {
    byte c = Serial.read();
    rx_last_ms = millis();

    switch (rx_state) {
      case 0:                                   // STX 대기 (그 밖의 바이트는 무시)
        if (c == STX) { rx_cmd = 0; rx_state = 1; }
        break;
      case 1:                                   // CMD
        rx_cmd = c;
        rx_state = 2;
        break;
      case 2:                                   // LEN
        rx_len = c;
        rx_idx = 0;
        if (rx_len > DATA_MAX) { send_nak(rx_cmd, ERR_LEN); rx_state = 0; }
        else rx_state = (rx_len == 0) ? 4 : 3;
        break;
      case 3:                                   // DATA
        rx_data[rx_idx++] = c;
        if (rx_idx >= rx_len) rx_state = 4;
        break;
      case 4:                                   // ETX 대기
        if (c == ETX) handle_packet();
        else send_nak(rx_cmd, ERR_FRAME);
        rx_state = 0;
        break;
    }
  }
}

// =============================================================
void setup() {
  // NeoPixel show()가 약 0.64ms 동안 인터럽트를 막으므로 여유 있는 9600bps 사용
  Serial.begin(9600, SERIAL_8O2);

  for (byte i = 0; i < LED_N; i++) pinMode(LED[i], OUTPUT);
  led_write(~0);

  // 스위치 : 입력 + 내부 풀업
  DDRB  &= ~(SW_KEY | SW_DEL | SW_SEND);
  PORTB |=  (SW_KEY | SW_DEL | SW_SEND);
  delay(5);
  sw_prev = PINB;

  // PCINT0 그룹 (PORTB)에서 PB2~PB4 감시
  PCMSK0 |= (1 << PCINT2) | (1 << PCINT3) | (1 << PCINT4);
  PCICR  |= (1 << PCIE0);

  // 릴레이 : OFF 값을 먼저 쓰고 출력으로 (켜지는 순간 딸깍 방지)
  digitalWrite(RELAY_PIN, LOW);
  pinMode(RELAY_PIN, OUTPUT);

  // 초음파
  digitalWrite(TRIG_PIN, LOW);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  dht.begin();

  buzzer_init();
  password_load();
  servo_move(LOCK_ANGLE);   // 켜지면 잠김 위치로

  ring.begin();
  ring.clear();
  ring.show();

  pot_value = analogRead(POT_PIN);
  unit = UNIT_MIN + (long)pot_value * (UNIT_MAX - UNIT_MIN) / 1023;
  unit_reported = unit;

  light_value = analogRead(LDR_PIN);
  light_base = (long)light_value * 16;   // 켜질 때 밝기를 처음 기준으로 (손전등을 비춘 뒤 켜면 좋음)

  interrupts();
  send_status();   // 부팅 직후 1회
}

void loop() {
  rx_task();             // PC 명령
  key_task();            // SW1 모스 키
  light_task();          // 조도센서 빛 모스 키
  sw_task();             // SW2 지우기, SW3 전송
  input_timeout_task();  // 입력 시간 초과
  pot_task();            // 가변저항 -> 단위 시간
  unit_show_task();      // 속도 막대 지우기
  play_task();           // 모스부호 재생
  flash_task();          // 링 번쩍임 끝내기
  beep_task();           // 알림음 끄기
  servo_task();          // 서보 신호 끊기
  lockout_task();        // 입력 잠금 깜빡임, 30초 뒤 풀기
  ultrasonic_task();     // 초음파 -> 사람 접근 / 떠남
  autolock_task();       // 열린 채 사람 없으면 자동 잠금
  dht_task();            // 온습도 (3초마다)
  fan_task();            // 습도 -> 환기 팬 릴레이
  sensor_report_task();  // EVT_SENSOR
}
