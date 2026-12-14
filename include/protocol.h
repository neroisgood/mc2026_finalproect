// =============================================================
//  protocol.h : PC <-> UNO 패킷 규칙 (프로토콜 명세서와 같은 값)
//
//  패킷 : | STX(0x02) | CMD | LEN | DATA (LEN 바이트) | ETX(0x03) |
//  통신 : 9600bps, 데이터 8비트, 홀수 패리티, 스톱비트 2 (SERIAL_8O2)
//  2바이트 값은 상위 바이트 먼저 보낸다.
// =============================================================
#pragma once
#include <Arduino.h>

const byte STX = 0x02;
const byte ETX = 0x03;
const byte DATA_MAX = 16;      // PC -> UNO 패킷의 DATA 최대 길이

// ---------- 명령 (PC -> UNO) ----------
const byte PING       = 0x01;  // LEN 0           -> ACK
const byte GET_STATUS = 0x02;  // LEN 0           -> STATUS
const byte PLAY       = 0x10;  // LEN 1~16 '0'~'9' -> ACK, 모스부호 재생
const byte STOP       = 0x11;  // LEN 0           -> ACK, 재생 중지
const byte SET_UNIT   = 0x20;  // LEN 2 (0 = 가변저항, 50~400ms 고정) -> ACK
const byte SET_SOUND  = 0x21;  // LEN 1 (0 끔, 1 켬) -> ACK
const byte SET_LIGHT  = 0x22;  // LEN 1 (0 끔, 1 켬) -> ACK, 조도센서 모스 입력
const byte SET_FAN    = 0x23;  // LEN 1 (0 자동, 1 강제 켬, 2 강제 끔) -> ACK, 환기 팬
const byte CLEAR      = 0x30;  // LEN 0           -> ACK, 입력 버퍼 비우기
const byte SAFE_OPEN    = 0x40;  // LEN 0         -> ACK, 금고 열기 (원격)
const byte SAFE_LOCK    = 0x41;  // LEN 0         -> ACK, 금고 잠그기
const byte SET_PASSWORD = 0x42;  // LEN 4~8 '0'~'9' -> ACK, 비밀번호 변경 (EEPROM 저장)

// ---------- 응답 (UNO -> PC, 명령 하나에 하나) ----------
const byte RSP_ACK    = 0x80;  // [받은 CMD]
const byte RSP_NAK    = 0x81;  // [받은 CMD, 오류 코드]
const byte RSP_STATUS = 0xB0;  // [상태, 단위시간(2), 출처, 소리, 빛 입력, 금고, 실패 수,
                               //  팬 모드, 팬, 접근, 기호 수, 기호 비트, 숫자들...]

// ---------- 이벤트 (UNO -> PC, 보드에서 일이 생길 때) ----------
const byte EVT_INPUT     = 0x90;  // [기호 수, 기호 비트, 숫자들...] 입력 상태가 바뀔 때
const byte EVT_DIGIT     = 0x91;  // [숫자 0~9, 기호 비트] 숫자 하나 해석 성공
const byte EVT_ERROR     = 0x92;  // [원인, 기호 비트] 입력 오류
const byte EVT_SAFE      = 0x93;  // [사건, 실패 수, 원인] 금고 상태 변화
const byte EVT_PLAY_DONE = 0x94;  // [0 완료 / 1 중지]
const byte EVT_UNIT      = 0x95;  // [단위시간(2), 가변저항 값(2)]
const byte EVT_LIGHT     = 0x96;  // [조도 값(2), 기준값(2), 가림(누름) 0/1] 0.5초마다 + 가림/뗌 순간
const byte EVT_SENSOR    = 0x97;  // [거리 cm(2), 온도x10(2, 부호 있음), 습도x10(2), 팬 0/1, 접근 0/1]
                                  // 1초마다 + 팬·접근이 바뀌는 순간. 온도·습도 0x7FFF = 못 읽음

// ---------- NAK 오류 코드 ----------
const byte ERR_CMD   = 1;  // 알 수 없는 CMD
const byte ERR_LEN   = 2;  // LEN이 명세와 다름
const byte ERR_RANGE = 3;  // 값이 범위 밖
const byte ERR_BUSY  = 4;  // 재생 중이라 실행 불가
const byte ERR_FRAME = 5;  // ETX 없음, 패킷 도중 50ms 이상 끊김

// ---------- EVT_ERROR 원인 ----------
const byte IN_ERR_PATTERN = 1;  // 숫자 모스부호에 없는 조합
const byte IN_ERR_TIMEOUT = 2;  // 5개를 다 넣기 전에 시간 초과
const byte IN_ERR_FULL    = 3;  // 숫자 버퍼(16자리) 가득 참
const byte IN_ERR_EMPTY   = 4;  // 보낼 숫자가 없는데 SW3

// ---------- 금고 상태 (STATUS) ----------
const byte SAFE_CLOSED  = 0;   // 닫힘
const byte SAFE_OPENED  = 1;   // 열림
const byte SAFE_LOCKOUT = 2;   // 3회 실패로 입력 잠금 중

// ---------- EVT_SAFE 사건 ----------
const byte SE_OPEN      = 1;   // 열림
const byte SE_CLOSE     = 2;   // 닫힘
const byte SE_WRONG     = 3;   // 비밀번호 틀림
const byte SE_LOCKOUT   = 4;   // 3회 실패 -> 30초 입력 잠금
const byte SE_UNLOCKOUT = 5;   // 입력 잠금 끝
const byte SE_PASSWORD  = 6;   // 비밀번호 변경
const byte SE_APPROACH  = 7;   // 사람 접근 (초음파 50cm 미만)
const byte SE_LEAVE     = 8;   // 사람 떠남 (60cm 초과)

// ---------- EVT_SAFE 원인 ----------
const byte BY_SWITCH = 0;
const byte BY_PC     = 1;
const byte BY_TIME   = 2;
const byte BY_SENSOR = 3;   // 초음파 (접근, 떠남, 자동 잠금)

// ---------- 환기 팬 모드 (SET_FAN, STATUS) ----------
const byte FAN_AUTO      = 0;   // 습도 60% 이상 켬, 55% 이하 끔
const byte FAN_FORCE_ON  = 1;
const byte FAN_FORCE_OFF = 2;
