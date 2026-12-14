"""
모스부호 금고 - PC 프로그램 (관리자 콘솔)
  - 보드에서 입력한 모스부호/숫자와 금고 상태를 실시간으로 표시
  - 원격 열기/잠그기, 비밀번호 변경
  - 숫자를 보내 보드에서 모스부호로 재생
  - 단위 시간, 소리, 버퍼 지우기, 상태 조회
  - 초음파 거리·사람 접근, 온도·습도, 환기 팬 상태 표시와 팬 모드 설정
  - 직접 HEX 패킷을 보내 오류 처리 시험

실행 : pip install pyserial  ->  python morse_pc.py
통신 : 9600bps, 8비트, 홀수 패리티, 스톱비트 2
"""
import queue
import threading
import time
import tkinter as tk
from tkinter import ttk, messagebox

import serial
from serial.tools import list_ports

BAUD = 9600
STX, ETX = 0x02, 0x03

# ---------- 명령 (PC -> UNO) ----------
PING, GET_STATUS, PLAY, STOP = 0x01, 0x02, 0x10, 0x11
SET_UNIT, SET_SOUND, SET_LIGHT, SET_FAN, CLEAR = 0x20, 0x21, 0x22, 0x23, 0x30
SAFE_OPEN, SAFE_LOCK, SET_PASSWORD = 0x40, 0x41, 0x42
# ---------- 응답 / 이벤트 (UNO -> PC) ----------
RSP_ACK, RSP_NAK, RSP_STATUS = 0x80, 0x81, 0xB0
EVT_INPUT, EVT_DIGIT, EVT_ERROR = 0x90, 0x91, 0x92
EVT_SAFE, EVT_PLAY_DONE, EVT_UNIT, EVT_LIGHT, EVT_SENSOR = 0x93, 0x94, 0x95, 0x96, 0x97

CMD_NAME = {
    PING: "PING", GET_STATUS: "GET_STATUS", PLAY: "PLAY", STOP: "STOP",
    SET_UNIT: "SET_UNIT", SET_SOUND: "SET_SOUND", SET_LIGHT: "SET_LIGHT",
    SET_FAN: "SET_FAN", CLEAR: "CLEAR",
    SAFE_OPEN: "SAFE_OPEN", SAFE_LOCK: "SAFE_LOCK", SET_PASSWORD: "SET_PASSWORD",
    RSP_ACK: "ACK", RSP_NAK: "NAK", RSP_STATUS: "STATUS",
    EVT_INPUT: "EVT_INPUT", EVT_DIGIT: "EVT_DIGIT", EVT_ERROR: "EVT_ERROR",
    EVT_SAFE: "EVT_SAFE", EVT_PLAY_DONE: "EVT_PLAY_DONE", EVT_UNIT: "EVT_UNIT", EVT_LIGHT: "EVT_LIGHT",
    EVT_SENSOR: "EVT_SENSOR",
}
NAK_REASON = {1: "알 수 없는 CMD", 2: "LEN 오류", 3: "값 범위 밖", 4: "재생 중", 5: "프레임 오류"}
IN_ERR = {1: "숫자에 없는 부호", 2: "입력 시간 초과", 3: "버퍼 가득 참", 4: "입력한 숫자 없음"}
SAFE_STATE = {0: ("닫힘", "#1f4e79"), 1: ("열림", "#1e8449"), 2: ("입력 잠금 (30초)", "#c0392b")}
SAFE_EVENT = {1: "금고 열림", 2: "금고 닫힘", 3: "비밀번호 틀림", 4: "3회 실패 → 30초 입력 잠금",
              5: "입력 잠금 해제", 6: "비밀번호 변경됨", 7: "사람 접근", 8: "사람 떠남"}
BY = {0: "스위치", 1: "PC", 2: "시간", 3: "초음파"}
FAN_MODE = {0: "자동", 1: "강제 켬", 2: "강제 끔"}
SENSOR_NONE = 0x7FFF     # 온도·습도를 아직 못 읽음
STATE_NAME = {0: "대기", 1: "입력 중", 2: "재생 중"}

# 숫자 모스부호 (점 = 0, 선 = 1, 첫 기호가 bit4)
MORSE = [0x1F, 0x0F, 0x07, 0x03, 0x01, 0x00, 0x10, 0x18, 0x1C, 0x1E]
RESPONSE_TIMEOUT = 0.5   # 명령을 보낸 뒤 응답을 기다리는 시간 (초)


def symbols_text(bits, count):
    """기호 비트를 '·−' 문자열로 (마지막 기호가 bit0)"""
    return "".join("−" if (bits >> (count - 1 - i)) & 1 else "·" for i in range(count))


def hexs(data):
    return " ".join(f"{b:02X}" for b in data)


def make_packet(cmd, data=b""):
    return bytes([STX, cmd, len(data)]) + bytes(data) + bytes([ETX])


class PacketParser:
    """보드가 보낸 바이트를 패킷으로 묶는 FSM (보드의 rx_task와 같은 구조)"""

    def __init__(self):
        self.state = 0
        self.cmd = 0
        self.length = 0
        self.data = bytearray()
        self.junk = bytearray()
        self.last = 0.0

    def feed(self, b, now):
        out = []
        if self.state != 0 and now - self.last > 0.2:
            out.append(("bad", "패킷 도중 끊김"))
            self.state = 0
        self.last = now

        if self.state == 0:
            if b == STX:
                if self.junk:
                    out.append(("junk", bytes(self.junk)))
                    self.junk.clear()
                self.state = 1
            else:
                self.junk.append(b)
        elif self.state == 1:
            self.cmd = b
            self.state = 2
        elif self.state == 2:
            self.length = b
            self.data = bytearray()
            self.state = 4 if b == 0 else 3
        elif self.state == 3:
            self.data.append(b)
            if len(self.data) >= self.length:
                self.state = 4
        else:
            if b == ETX:
                out.append(("pkt", self.cmd, bytes(self.data)))
            else:
                out.append(("bad", f"ETX 자리에 {b:02X}"))
            self.state = 0
        return out


class App:
    def __init__(self, root):
        self.root = root
        self.ser = None
        self.reader = None
        self.running = False
        self.rxq = queue.Queue()
        self.pending = None            # (cmd, 보낸 시각)
        root.title("모스부호 금고 - 관리자 콘솔")
        root.geometry("960x780")
        root.minsize(820, 640)
        self.build_ui()
        self.refresh_ports()
        self.root.after(30, self.poll)

    # ------------------------------------------------------------ UI
    def build_ui(self):
        top = ttk.Frame(self.root, padding=6)
        top.pack(fill="x")
        ttk.Label(top, text="포트").pack(side="left")
        self.port_cb = ttk.Combobox(top, width=30, state="readonly")
        self.port_cb.pack(side="left", padx=4)
        ttk.Button(top, text="새로고침", command=self.refresh_ports).pack(side="left")
        self.conn_btn = ttk.Button(top, text="연결", command=self.toggle_connect)
        self.conn_btn.pack(side="left", padx=4)
        self.conn_lbl = ttk.Label(top, text="연결 안 됨", foreground="gray")
        self.conn_lbl.pack(side="left", padx=8)

        # ---- 아래 : 로그 ----
        logf = ttk.LabelFrame(self.root, text="통신 로그", padding=4)
        logf.pack(side="bottom", fill="x", padx=6, pady=(0, 6))
        self.log = tk.Text(logf, height=8, font=("Courier", 11))
        self.log.pack(fill="both", expand=True)
        body = ttk.Frame(self.root, padding=6)
        body.pack(fill="both", expand=True)

        # ---- 왼쪽 : 보드 상태 ----
        left = ttk.LabelFrame(body, text="보드 입력 (UNO → PC)", padding=8)
        left.pack(side="left", fill="both", expand=True)

        safe = ttk.Frame(left)
        safe.pack(fill="x", pady=(0, 8))
        ttk.Label(safe, text="금고").pack(side="left")
        self.safe_lbl = tk.Label(safe, text="-", font=("Helvetica", 26, "bold"), fg="gray")
        self.safe_lbl.pack(side="left", padx=10)
        self.fail_lbl = ttk.Label(safe, text="실패 0/3")
        self.fail_lbl.pack(side="left")

        ttk.Label(left, text="입력 중인 기호").pack(anchor="w")
        self.sym_lbl = tk.Label(left, text="_ _ _ _ _", font=("Courier", 32, "bold"))
        self.sym_lbl.pack(anchor="w")

        ttk.Label(left, text="입력한 숫자 (SW3 = 비밀번호 확인)").pack(anchor="w", pady=(8, 0))
        self.buf_lbl = tk.Label(left, text="", font=("Courier", 24), fg="navy")
        self.buf_lbl.pack(anchor="w")

        info = ttk.Frame(left)
        info.pack(fill="x", pady=8)
        self.state_lbl = ttk.Label(info, text="상태: -")
        self.state_lbl.grid(row=0, column=0, sticky="w")
        self.unit_lbl = ttk.Label(info, text="단위 시간: - ms")
        self.unit_lbl.grid(row=1, column=0, sticky="w")
        self.pot_lbl = ttk.Label(info, text="가변저항: -")
        self.pot_lbl.grid(row=2, column=0, sticky="w")
        self.pot_bar = ttk.Progressbar(info, maximum=1023, length=200)
        self.pot_bar.grid(row=2, column=1, padx=6)
        self.light_lbl = ttk.Label(info, text="조도센서: -")
        self.light_lbl.grid(row=3, column=0, sticky="w")
        self.light_bar = ttk.Progressbar(info, maximum=1023, length=200)
        self.light_bar.grid(row=3, column=1, padx=6)
        self.dist_lbl = ttk.Label(info, text="거리: - cm")
        self.dist_lbl.grid(row=4, column=0, sticky="w")
        self.near_lbl = ttk.Label(info, text="접근: -")
        self.near_lbl.grid(row=4, column=1, sticky="w", padx=6)
        self.temp_lbl = ttk.Label(info, text="온도: - ℃")
        self.temp_lbl.grid(row=5, column=0, sticky="w")
        self.hum_lbl = ttk.Label(info, text="습도: - %")
        self.hum_lbl.grid(row=5, column=1, sticky="w", padx=6)
        self.fan_lbl = ttk.Label(info, text="환기 팬: -")
        self.fan_lbl.grid(row=6, column=0, columnspan=2, sticky="w")
        self.fan_mode = 0              # 마지막으로 알게 된 팬 모드
        self.fan_mode_req = 0          # 보낸 SET_FAN 값 (ACK가 오면 fan_mode로)
        self.fan_on = None             # 마지막으로 받은 팬 상태 (None = 아직 모름)

        ttk.Label(left, text="금고 기록").pack(anchor="w")
        self.num_list = tk.Listbox(left, height=5, font=("Helvetica", 13))
        self.num_list.pack(fill="both", expand=True)

        # ---- 오른쪽 : 명령 ----
        right = ttk.LabelFrame(body, text="명령 (PC → UNO)", padding=8)
        right.pack(side="left", fill="y", padx=(8, 0))

        ttk.Label(right, text="금고 (원격)").pack(anchor="w")
        row = ttk.Frame(right)
        row.pack(fill="x")
        ttk.Button(row, text="열기", command=lambda: self.send(SAFE_OPEN)).pack(side="left")
        ttk.Button(row, text="잠그기", command=lambda: self.send(SAFE_LOCK)).pack(side="left", padx=2)

        fanf = ttk.LabelFrame(right, text="환기 팬 (DC 모터)", padding=6)
        fanf.pack(fill="x", pady=(10, 0))
        self.fan_state_lbl = tk.Label(fanf, text="-", font=("Helvetica", 15, "bold"), fg="gray")
        self.fan_state_lbl.pack(anchor="w")
        row = ttk.Frame(fanf)
        row.pack(fill="x", pady=(4, 0))
        for v, text in ((1, "켜기"), (2, "끄기"), (0, "자동")):
            ttk.Button(row, text=text, width=6,
                       command=lambda v=v: self.cmd_fan(v)).pack(side="left", padx=(0, 2))
        ttk.Label(fanf, text="자동 : 습도 60% 이상 켬, 55% 이하 끔",
                  foreground="gray").pack(anchor="w", pady=(4, 0))

        ttk.Label(right, text="새 비밀번호 (숫자 4~8자리)").pack(anchor="w", pady=(10, 0))
        row = ttk.Frame(right)
        row.pack(fill="x")
        self.pw_ent = ttk.Entry(row, width=12, show="*")
        self.pw_ent.pack(side="left")
        ttk.Button(row, text="변경", command=self.cmd_password).pack(side="left", padx=2)

        ttk.Label(right, text="모스부호로 재생할 숫자 (1~16자리)").pack(anchor="w", pady=(10, 0))
        row = ttk.Frame(right)
        row.pack(fill="x")
        self.play_ent = ttk.Entry(row, width=18)
        self.play_ent.pack(side="left")
        self.play_ent.bind("<Return>", lambda e: self.cmd_play())
        ttk.Button(row, text="재생", command=self.cmd_play).pack(side="left", padx=2)
        ttk.Button(row, text="중지", command=lambda: self.send(STOP)).pack(side="left")

        ttk.Label(right, text="단위 시간 ms (50~400, 0 = 가변저항)").pack(anchor="w", pady=(10, 0))
        row = ttk.Frame(right)
        row.pack(fill="x")
        self.unit_ent = ttk.Entry(row, width=8)
        self.unit_ent.insert(0, "0")
        self.unit_ent.pack(side="left")
        ttk.Button(row, text="설정", command=self.cmd_unit).pack(side="left", padx=2)

        self.sound_var = tk.IntVar(value=1)
        ttk.Checkbutton(right, text="부저 소리", variable=self.sound_var,
                        command=lambda: self.send(SET_SOUND, [self.sound_var.get()])).pack(anchor="w", pady=(10, 0))
        self.light_var = tk.IntVar(value=1)
        ttk.Checkbutton(right, text="조도센서(빛) 모스 입력", variable=self.light_var,
                        command=lambda: self.send(SET_LIGHT, [self.light_var.get()])).pack(anchor="w")
        self.light_log_var = tk.IntVar(value=0)
        ttk.Checkbutton(right, text="조도 값 0.5초마다 로그에 표시",
                        variable=self.light_log_var).pack(anchor="w")
        self.light_on = False          # 마지막으로 받은 가림(누름) 상태
        self.light_on_t = 0.0          # 가리기 시작한 시각 (PC 기준)

        row = ttk.Frame(right)
        row.pack(fill="x", pady=(10, 0))
        ttk.Button(row, text="상태 조회", command=lambda: self.send(GET_STATUS)).pack(side="left")
        ttk.Button(row, text="PING", command=lambda: self.send(PING)).pack(side="left", padx=2)
        ttk.Button(row, text="입력 지우기", command=lambda: self.send(CLEAR)).pack(side="left")

        ttk.Label(right, text="HEX 직접 보내기 (오류 시험용)").pack(anchor="w", pady=(10, 0))
        row = ttk.Frame(right)
        row.pack(fill="x")
        self.raw_ent = ttk.Entry(row, width=22)
        self.raw_ent.insert(0, "02 10 01 41 03")
        self.raw_ent.pack(side="left")
        ttk.Button(row, text="보내기", command=self.cmd_raw).pack(side="left", padx=2)

        table = "숫자 모스부호\n" + "\n".join(
            f"  {d} : {symbols_text(MORSE[d], 5)}" for d in [1, 2, 3, 4, 5, 6, 7, 8, 9, 0])
        table += "\n\nSW1 누르기 또는 손전등 비춘 조도센서 가리기\n점 : 짧게 (2단위 미만)\n선 : 길게 (2단위 이상)\nSW2 지우기\nSW3 비밀번호 확인 / 열렸으면 잠그기"
        # 표가 길어 창에 다 들어가지 않으므로 버튼으로 따로 연다
        ttk.Button(right, text="모스부호 표 / 조작법",
                   command=lambda: self.show_table(table)).pack(anchor="w", pady=(10, 0))

        self.log.tag_config("tx", foreground="blue")
        self.log.tag_config("rx", foreground="black")
        self.log.tag_config("err", foreground="red")
        self.log.tag_config("evt", foreground="darkgreen")

    def show_table(self, text):
        win = tk.Toplevel(self.root)
        win.title("모스부호 표 / 조작법")
        ttk.Label(win, text=text, font=("Courier", 12), justify="left", padding=12).pack()
        ttk.Button(win, text="닫기", command=win.destroy).pack(pady=(0, 10))

    def write_log(self, text, tag="rx"):
        t = time.strftime("%H:%M:%S")
        self.log.insert("end", f"{t}  {text}\n", tag)
        self.log.see("end")

    # ------------------------------------------------------------ 연결
    def refresh_ports(self):
        ports = [p.device for p in list_ports.comports()]
        self.port_cb["values"] = ports
        if ports and not self.port_cb.get():
            usb = [p for p in ports if "usb" in p.lower() or "COM" in p]
            self.port_cb.set(usb[0] if usb else ports[0])

    def toggle_connect(self):
        if self.ser:
            self.disconnect()
            return
        port = self.port_cb.get()
        if not port:
            messagebox.showwarning("포트", "포트를 선택하세요.")
            return
        try:
            self.ser = serial.Serial(port, BAUD, bytesize=serial.EIGHTBITS,
                                     parity=serial.PARITY_ODD,
                                     stopbits=serial.STOPBITS_TWO, timeout=0.05)
        except serial.SerialException as e:
            messagebox.showerror("연결 실패", str(e))
            self.ser = None
            return
        self.running = True
        self.reader = threading.Thread(target=self.read_loop, daemon=True)
        self.reader.start()
        self.conn_btn.config(text="해제")
        self.conn_lbl.config(text=f"{port} 연결됨 (보드 재시작 중...)", foreground="green")
        self.write_log(f"{port} 연결 - 보드가 리셋되면 STATUS가 한 번 옵니다", "evt")

    def disconnect(self):
        self.running = False
        if self.reader:
            self.reader.join(timeout=0.5)
        try:
            self.ser.close()
        except Exception:
            pass
        self.ser = None
        self.conn_btn.config(text="연결")
        self.conn_lbl.config(text="연결 안 됨", foreground="gray")

    def read_loop(self):
        """별도 스레드 : 시리얼에서 바이트를 읽어 패킷으로 묶은 뒤 큐에 넣는다"""
        parser = PacketParser()
        while self.running:
            try:
                data = self.ser.read(self.ser.in_waiting or 1)
            except serial.SerialException as e:
                self.rxq.put(("lost", str(e)))
                return
            now = time.time()
            for b in data:
                for item in parser.feed(b, now):
                    self.rxq.put(item)

    # ------------------------------------------------------------ 송신
    def send(self, cmd, data=()):
        if not self.ser:
            messagebox.showwarning("연결", "먼저 보드에 연결하세요.")
            return
        pkt = make_packet(cmd, bytes(data))
        self.ser.write(pkt)
        self.pending = (cmd, time.time())
        self.write_log(f"TX {CMD_NAME.get(cmd, hex(cmd)):<10} {hexs(pkt)}", "tx")

    def cmd_play(self):
        s = self.play_ent.get().strip()
        if not (1 <= len(s) <= 16 and s.isdigit()):
            messagebox.showwarning("입력", "숫자만 1~16자리로 입력하세요.")
            return
        self.send(PLAY, s.encode())

    def cmd_password(self):
        s = self.pw_ent.get().strip()
        if not (4 <= len(s) <= 8 and s.isdigit()):
            messagebox.showwarning("입력", "비밀번호는 숫자 4~8자리입니다.")
            return
        if messagebox.askyesno("비밀번호 변경", f"비밀번호를 {len(s)}자리 새 값으로 바꿀까요?"):
            self.send(SET_PASSWORD, s.encode())
            self.pw_ent.delete(0, "end")

    def show_safe(self, state, fails):
        text, color = SAFE_STATE.get(state, (str(state), "gray"))
        self.safe_lbl.config(text=text, fg=color)
        self.fail_lbl.config(text=f"실패 {fails}/3")

    def cmd_unit(self):
        try:
            v = int(self.unit_ent.get())
        except ValueError:
            messagebox.showwarning("입력", "정수를 입력하세요.")
            return
        if v != 0 and not 50 <= v <= 400:
            messagebox.showwarning("입력", "0 또는 50~400 사이로 입력하세요.")
            return
        self.send(SET_UNIT, [v >> 8, v & 0xFF])

    def cmd_fan(self, mode):
        self.fan_mode_req = mode
        self.send(SET_FAN, [mode])

    def cmd_raw(self):
        """검사 없이 그대로 보낸다 : 보드의 오류 처리(NAK)를 확인하는 용도"""
        if not self.ser:
            messagebox.showwarning("연결", "먼저 보드에 연결하세요.")
            return
        try:
            data = bytes(int(x, 16) for x in self.raw_ent.get().split())
        except ValueError:
            messagebox.showwarning("입력", "예: 02 10 01 41 03")
            return
        self.ser.write(data)
        if len(data) >= 2 and data[0] == STX:
            self.pending = (data[1], time.time())
        self.write_log(f"TX RAW        {hexs(data)}", "tx")

    # ------------------------------------------------------------ 수신 처리
    def poll(self):
        while not self.rxq.empty():
            item = self.rxq.get()
            if item[0] == "pkt":
                self.handle(item[1], item[2])
            elif item[0] == "bad":
                self.write_log(f"RX 깨진 패킷: {item[1]}", "err")
            elif item[0] == "junk":
                self.write_log(f"RX 패킷 밖 데이터: {hexs(item[1])}", "err")
            elif item[0] == "lost":
                self.write_log(f"연결 끊김: {item[1]}", "err")
                self.disconnect()
        if self.pending and time.time() - self.pending[1] > RESPONSE_TIMEOUT:
            self.write_log(f"응답 없음: {CMD_NAME.get(self.pending[0], hex(self.pending[0]))}", "err")
            self.pending = None
        self.root.after(30, self.poll)

    def show_input(self, count, bits, digits):
        marks = list(symbols_text(bits, count)) + ["_"] * (5 - count)
        self.sym_lbl.config(text=" ".join(marks))
        self.buf_lbl.config(text=digits)

    def show_fan(self, on, mode=None):
        if mode is not None:
            self.fan_mode = mode
        on = bool(on)
        mode_text = FAN_MODE.get(self.fan_mode, "?")
        self.fan_lbl.config(text=f"환기 팬: {'켜짐' if on else '꺼짐'} ({mode_text})",
                            foreground="green" if on else "black")
        self.fan_state_lbl.config(text=f"{'● 돌아가는 중' if on else '○ 멈춤'}   ({mode_text})",
                                  fg="green" if on else "gray")
        if self.fan_on is not None and on != self.fan_on:   # 켜짐/꺼짐이 바뀐 순간만 로그
            self.write_log(f"RX 환기 팬 {'켜짐' if on else '꺼짐'} ({mode_text})", "evt")
        self.fan_on = on

    def show_near(self, near):
        self.near_lbl.config(text=f"접근: {'● 사람 있음' if near else '없음'}",
                             foreground="darkorange" if near else "black")

    def handle(self, cmd, d):
        name = CMD_NAME.get(cmd, f"0x{cmd:02X}")
        raw = hexs(bytes([STX, cmd, len(d)]) + d + bytes([ETX]))

        if cmd in (RSP_ACK, RSP_NAK, RSP_STATUS):
            self.pending = None

        if cmd == RSP_ACK and len(d) == 1:
            if d[0] == SET_FAN:                   # 보드가 받아들였을 때 모드를 바꿈
                self.fan_mode = self.fan_mode_req
                self.show_fan(self.fan_on)
            self.write_log(f"RX ACK        {CMD_NAME.get(d[0], hex(d[0]))}   [{raw}]")
        elif cmd == RSP_NAK and len(d) == 2:
            self.write_log(f"RX NAK        {CMD_NAME.get(d[0], hex(d[0]))}: "
                           f"{NAK_REASON.get(d[1], d[1])}   [{raw}]", "err")
        elif cmd == RSP_STATUS and len(d) >= 13:
            unit = (d[1] << 8) | d[2]
            src = "가변저항" if d[3] else "PC"
            self.state_lbl.config(text=f"상태: {STATE_NAME.get(d[0], d[0])}   "
                                       f"소리: {'켬' if d[4] else '끔'}")
            self.unit_lbl.config(text=f"단위 시간: {unit} ms ({src})")
            self.sound_var.set(d[4])
            self.light_var.set(d[5])
            self.show_safe(d[6], d[7])
            self.show_fan(d[9], d[8])
            self.show_near(d[10])
            self.show_input(d[11], d[12], d[13:].decode(errors="replace"))
            self.conn_lbl.config(text=f"{self.port_cb.get()} 연결됨", foreground="green")
            self.write_log(f"RX STATUS     {STATE_NAME.get(d[0], d[0])}, 단위 {unit}ms({src}), "
                           f"빛 입력 {'켬' if d[5] else '끔'}, "
                           f"금고 {SAFE_STATE.get(d[6], ('?',))[0]}, 실패 {d[7]}, "
                           f"팬 {FAN_MODE.get(d[8], d[8])}/{'켜짐' if d[9] else '꺼짐'}, "
                           f"접근 {'있음' if d[10] else '없음'}, "
                           f"숫자 '{d[13:].decode(errors='replace')}'   [{raw}]")
        elif cmd == EVT_INPUT and len(d) >= 2:
            self.show_input(d[0], d[1], d[2:].decode(errors="replace"))
        elif cmd == EVT_DIGIT and len(d) == 2:
            self.write_log(f"RX 숫자 {d[0]} 입력  ({symbols_text(d[1], 5)})   [{raw}]", "evt")
        elif cmd == EVT_ERROR and len(d) == 2:
            self.write_log(f"RX 입력 오류: {IN_ERR.get(d[0], d[0])}   [{raw}]", "err")
        elif cmd == EVT_SAFE and len(d) == 3:
            ev, fails, by = d
            msg = f"{SAFE_EVENT.get(ev, ev)} ({BY.get(by, by)})"
            if ev == 2 and by == 3:
                msg = "자동 잠금 (열린 채 사람 없음 10초)"
            if ev in (7, 8):
                self.show_near(ev == 7)
            if ev in (3, 4):
                msg += f"  실패 {fails}/3"
            state = {1: 1, 2: 0, 3: 0, 4: 2, 5: 0}.get(ev)
            if state is not None:
                self.show_safe(state, fails)
            self.num_list.insert(0, f"{time.strftime('%H:%M:%S')}   {msg}")
            self.write_log(f"RX {msg}   [{raw}]", "err" if ev in (3, 4) else "evt")
        elif cmd == EVT_PLAY_DONE and len(d) == 1:
            self.state_lbl.config(text="상태: 대기")
            self.write_log(f"RX 재생 {'완료' if d[0] == 0 else '중지'}   [{raw}]", "evt")
        elif cmd == EVT_UNIT and len(d) == 4:
            unit = (d[0] << 8) | d[1]
            pot = (d[2] << 8) | d[3]
            self.unit_lbl.config(text=f"단위 시간: {unit} ms (가변저항)")
            self.pot_lbl.config(text=f"가변저항: {pot}")
            self.pot_bar["value"] = pot
        elif cmd == EVT_LIGHT and len(d) == 5:
            val = (d[0] << 8) | d[1]
            base = (d[2] << 8) | d[3]
            self.light_lbl.config(text=f"조도센서: {val} (기준 {base}, 누름 {base - 150}↓)"
                                       + ("  ● 가림(누름)" if d[4] else ""))
            self.light_bar["value"] = val
            on = bool(d[4])
            if on != self.light_on:              # 가림/뗌 순간 : 항상 로그
                self.light_on = on
                if on:
                    self.light_on_t = time.time()
                    self.write_log(f"RX 빛 가림    값 {val} (기준 {base})   [{raw}]", "evt")
                else:
                    ms = int((time.time() - self.light_on_t) * 1000)
                    self.write_log(f"RX 빛 뗌      값 {val} (기준 {base}), 약 {ms}ms 가림   [{raw}]", "evt")
            elif self.light_log_var.get():       # 주기 보고 : 체크했을 때만
                self.write_log(f"RX 조도       값 {val} (기준 {base}, 누름 {base - 150}↓)   [{raw}]")
        elif cmd == EVT_SENSOR and len(d) == 8:   # 1초마다 오므로 로그에는 찍지 않음
            dist = (d[0] << 8) | d[1]
            temp = (d[2] << 8) | d[3]
            hum = (d[4] << 8) | d[5]
            self.dist_lbl.config(text=f"거리: {dist} cm" if dist else "거리: 범위 밖")
            if temp == SENSOR_NONE:
                self.temp_lbl.config(text="온도: - ℃")
            else:
                if temp >= 0x8000:                # 부호 있는 16비트
                    temp -= 0x10000
                self.temp_lbl.config(text=f"온도: {temp / 10:.1f} ℃")
            self.hum_lbl.config(text="습도: - %" if hum == SENSOR_NONE else f"습도: {hum / 10:.1f} %")
            self.show_fan(d[6])
            self.show_near(d[7])
        else:
            self.write_log(f"RX 명세와 다른 패킷 {name}   [{raw}]", "err")


if __name__ == "__main__":
    root = tk.Tk()
    App(root)
    root.mainloop()
