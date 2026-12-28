"""서보 연속 왕복 구동 + 션트(R3, 2.5 mΩ) 전류 기록 도구.

기존 펌웨어를 그대로 사용한다 (0x100 각도 6바이트 -> 0x101 ACK, 500 kbit/s).
can_slider_gui.py 와 같은 폴더에 두고 실행한다. 슬라이더 GUI는 먼저 닫을 것.
"""

import csv
import queue
import threading
import time
import tkinter as tk
from datetime import datetime
from pathlib import Path
from tkinter import messagebox, ttk

import can

from can_slider_gui import CAN_ACK_ID, CAN_BITRATE, CAN_ID, prepare_libusb

SERVO_COUNT = 6
SHUNT_MOHM = 2.5          # R3. mV / mΩ = A
SEND_PERIOD = 0.04        # 25 Hz (펌웨어 루프는 20 ms)
MAX_SPEED = 45            # 펌웨어 제한: 10 us / 20 ms = 약 45 deg/s (500~2500 us 기준)
ACK_TIMEOUT = 1.0
ACK_GAP_LOG = 0.3         # 이보다 오래 끊겼다 돌아오면 로그에 남김
STATUS_ID = 0x102         # 펌웨어 디버그 상태 (구버전 펌웨어는 보내지 않음)
CSV_PATH = Path(__file__).with_name("shunt_log.csv")
LOG_PATH = Path(__file__).with_name("can_debug_log.txt")


def reset_reason(flags):
    """RCC_CSR[31:24] -> 초기화 원인. 전원이 끊겨도 NRST 플래그가 함께 켜진다."""
    for bit, text in ((0x08, "전원 꺼짐/저전압"), (0x20, "독립 워치독"), (0x40, "윈도 워치독"),
                      (0x10, "소프트웨어/디버거"), (0x80, "저전력 모드"), (0x04, "NRST 핀(리셋 버튼 등)")):
        if flags & bit:
            return text
    return "원인 플래그 없음"


def limits(servo):
    """펌웨어가 받아들이는 각도 범위. 6번 채널은 90도 이상만 유효."""
    return (90, 180) if servo == 5 else (0, 180)


def sweep_angle(elapsed, low, high, speed):
    """가운데에서 출발해 low~high를 쉬지 않고 왕복하는 삼각파 각도."""
    span = high - low
    position = (span / 2 + elapsed * speed) % (2 * span)
    return round(low + (position if position <= span else 2 * span - position))


class LoadRunner(threading.Thread):
    """명령을 주기적으로 보내고 ACK를 감시한다. 끝나면 마지막 각도에서 멈춘다."""

    def __init__(self, bus, ranges, speed, duration):
        super().__init__(daemon=True)
        self.bus = bus
        self.ranges = ranges          # {채널 인덱스: (최소, 최대)}
        self.speed = speed
        self.duration = duration      # 0이면 정지 버튼을 누를 때까지
        self.stop_event = threading.Event()
        self.elapsed = 0.0
        self.angles = [90] * SERVO_COUNT
        self.result = ""
        self.normal_end = False
        self.events = queue.Queue()   # 화면 로그로 보낼 문구
        self.sent = self.acked = 0
        self.max_gap = 0.0
        self.uptime = None            # MCU가 켜진 뒤 지난 시간(초)

    def run(self):
        try:
            self.result = self._loop()
        except Exception as exc:
            self.normal_end = False
            self.result = f"CAN 오류로 중단: {type(exc).__name__}: {exc}"

    def _on_status(self, data):
        """MCU 상태 프레임 처리. 가동 시간이 줄었으면 초기화된 것이다."""
        flags, uptime, tec, rec = data[0], data[1] | data[2] << 8, data[3], data[4]
        previous, self.uptime = self.uptime, uptime
        if previous is None:
            self.events.put(f"MCU 가동 {uptime}초째, 마지막 초기화 원인: {reset_reason(flags)}")
        elif uptime < previous:
            return f"MCU 초기화 감지! 원인: {reset_reason(flags)}"
        if tec >= 96 or rec >= 96:
            self.events.put(f"CAN 오류 많음 (TEC={tec}, REC={rec}): 배선/종단저항 확인")
        return None

    def _flush(self):
        """이전 구동 때 UCAN에 쌓인 프레임을 버린다. 안 버리면 옛 상태를 새 것으로 읽는다."""
        deadline = time.monotonic() + 0.3
        while time.monotonic() < deadline and self.bus.recv(timeout=0.005) is not None:
            pass

    def _on_ack(self, last_ack):
        now = time.monotonic()
        gap = now - last_ack
        unanswered = self.sent - self.sent_at_ack
        self.sent_at_ack = self.sent
        self.acked += 1
        self.max_gap = max(self.max_gap, gap)
        if gap > ACK_GAP_LOG:
            # 끊긴 동안 PC가 명령을 제때 보냈는지로 어느 쪽 문제인지 가른다.
            if unanswered < gap / SEND_PERIOD / 2:
                self.events.put(f"{gap:.2f}초 끊김: PC~UCAN(USB) 쪽 지연, 명령 {unanswered}개만 나감 "
                                f"(전송 최대 {self.slow_send:.2f}초, 수신 최대 {self.slow_recv:.2f}초)")
            else:
                self.events.put(f"{gap:.2f}초 끊김: 명령 {unanswered}개를 보냈지만 보드 응답 없음 (CAN/보드 쪽)")
        self.slow_send = self.slow_recv = 0.0
        return now

    def _loop(self):
        self._flush()
        self.sent_at_ack = 0
        self.slow_send = self.slow_recv = 0.0
        moved = 0.0       # 왕복 동작용 시계. 통신이 끊긴 동안은 멈춰 각도가 건너뛰지 않는다.
        start = last_ack = next_send = last_cycle = time.monotonic()
        while not self.stop_event.is_set():
            now = time.monotonic()
            self.elapsed = now - start
            if self.duration and self.elapsed >= self.duration:
                self.normal_end = True
                return f"설정 시간 {self.duration:g}초가 끝나 자동 정지 (고장 아님)"
            if (now - last_ack > ACK_TIMEOUT
                    and (self.sent - self.sent_at_ack) * SEND_PERIOD >= ACK_TIMEOUT * 0.8):
                return "1초간 STM32 ACK(0x101)가 없어 중단. 전원과 CAN 배선 확인"

            moved += min(now - last_cycle, 2 * SEND_PERIOD)
            last_cycle = now
            for servo, (low, high) in self.ranges.items():
                self.angles[servo] = sweep_angle(moved, low, high, self.speed)
            self.bus.send(can.Message(arbitration_id=CAN_ID, is_extended_id=False,
                                      data=self.angles), timeout=0.5)
            self.slow_send = max(self.slow_send, time.monotonic() - now)
            self.sent += 1

            next_send = max(next_send + SEND_PERIOD, now)
            while (left := next_send - time.monotonic()) > 0:
                # gs_usb는 timeout=0을 무한 대기로 처리하므로 최소 2 ms를 준다.
                before = time.monotonic()
                reply = self.bus.recv(timeout=max(left, 0.002))
                self.slow_recv = max(self.slow_recv, time.monotonic() - before)
                if reply is None or reply.is_extended_id or reply.is_error_frame:
                    continue
                if reply.arbitration_id == CAN_ACK_ID:
                    last_ack = self._on_ack(last_ack)
                elif reply.arbitration_id == STATUS_ID and len(reply.data) >= 5:
                    problem = self._on_status(reply.data)
                    if problem:
                        return problem
        self.normal_end = True
        return "사용자 정지"


class App(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("서보 부하 구동 / 션트 전류 기록")
        self.resizable(False, False)
        self.bus = None
        self.runner = None
        pad = {"padx": 12, "pady": 6, "sticky": "ew"}

        conn = ttk.LabelFrame(self, text="UCAN 연결", padding=10)
        conn.grid(row=1, column=0, **pad)
        self.interface = tk.StringVar(value="gs_usb")
        self.channel = tk.StringVar(value="COM5")
        ttk.Combobox(conn, textvariable=self.interface, values=("gs_usb", "slcan"),
                     state="readonly", width=9).pack(side="left")
        ttk.Label(conn, text="COM (slcan만)").pack(side="left", padx=(12, 4))
        ttk.Entry(conn, textvariable=self.channel, width=8).pack(side="left")
        self.connect_button = ttk.Button(conn, text="연결", command=self.toggle_connection)
        self.connect_button.pack(side="left", padx=12)

        servo_frame = ttk.LabelFrame(self, text="움직일 서보와 왕복 범위 (도)", padding=10)
        servo_frame.grid(row=2, column=0, **pad)
        self.enabled, self.lows, self.highs = [], [], []
        for i in range(SERVO_COUNT):
            on = tk.BooleanVar(value=False)
            low = tk.StringVar(value="100" if i == 5 else "60")
            high = tk.StringVar(value="140" if i == 5 else "120")
            self.enabled.append(on)
            self.lows.append(low)
            self.highs.append(high)
            name = f"SRV{i + 1}"
            ttk.Checkbutton(servo_frame, text=name, variable=on).grid(row=i, column=0, sticky="w")
            lo, hi = limits(i)
            ttk.Spinbox(servo_frame, from_=lo, to=hi, textvariable=low, width=6).grid(
                row=i, column=1, padx=(16, 4), pady=2)
            ttk.Label(servo_frame, text="~").grid(row=i, column=2)
            ttk.Spinbox(servo_frame, from_=lo, to=hi, textvariable=high, width=6).grid(
                row=i, column=3, padx=4)
        ttk.Label(servo_frame, text="체크하지 않은 서보는 90도로 이동해 유지됩니다.").grid(
            row=SERVO_COUNT, column=0, columnspan=4, sticky="w", pady=(6, 0))

        run = ttk.LabelFrame(self, text="구동", padding=10)
        run.grid(row=3, column=0, **pad)
        self.speed = tk.StringVar(value="40")
        self.duration = tk.StringVar(value="60")
        ttk.Label(run, text=f"속도 (도/초, 최대 {MAX_SPEED})").grid(row=0, column=0, sticky="w")
        ttk.Entry(run, textvariable=self.speed, width=7).grid(row=0, column=1, padx=6)
        ttk.Label(run, text="시간 (초, 0=계속)").grid(row=0, column=2, padx=(12, 0))
        ttk.Entry(run, textvariable=self.duration, width=7).grid(row=0, column=3, padx=6)
        self.start_button = ttk.Button(run, text="시작", command=self.start, state="disabled")
        self.start_button.grid(row=1, column=0, pady=(8, 0), sticky="w")
        ttk.Button(run, text="정지 (Esc)", command=self.stop).grid(
            row=1, column=1, columnspan=2, pady=(8, 0), sticky="w")

        meas = ttk.LabelFrame(self, text="R3 양단 전압 -> 전류", padding=10)
        meas.grid(row=4, column=0, **pad)
        self.zero = tk.StringVar(value="0.0")
        self.reading = tk.StringVar()
        self.note = tk.StringVar()
        self.current = tk.StringVar(value="전류: -")
        for col, (text, var, width) in enumerate((
                ("영점 (mV)", self.zero, 7), ("측정값 (mV)", self.reading, 8),
                ("메모", self.note, 20))):
            ttk.Label(meas, text=text).grid(row=0, column=col, sticky="w", padx=4)
            ttk.Entry(meas, textvariable=var, width=width).grid(row=1, column=col, padx=4)
        ttk.Button(meas, text="CSV 기록", command=self.record).grid(row=1, column=3, padx=4)
        ttk.Label(meas, textvariable=self.current).grid(
            row=2, column=0, columnspan=4, sticky="w", padx=4, pady=(6, 0))
        self.zero.trace_add("write", self.update_current)
        self.reading.trace_add("write", self.update_current)

        debug = ttk.LabelFrame(self, text=f"디버그 로그 ({LOG_PATH.name}에도 저장)", padding=10)
        debug.grid(row=1, column=1, rowspan=4, padx=(0, 12), pady=6, sticky="nsew")
        self.counters = tk.StringVar(value="보냄 0 / ACK 0")
        ttk.Label(debug, textvariable=self.counters).pack(anchor="w")
        scroll = ttk.Scrollbar(debug)
        scroll.pack(side="right", fill="y")
        self.log_box = tk.Text(debug, width=58, height=20, wrap="word", state="disabled",
                               font=("TkDefaultFont", 10), yscrollcommand=scroll.set)
        self.log_box.pack(side="left", fill="both", expand=True, pady=(6, 0))
        scroll.configure(command=self.log_box.yview)

        self.status_label = tk.Label(self, anchor="w", padx=12, pady=10, wraplength=820,
                                     justify="left", font=("TkDefaultFont", 14, "bold"))
        self.status_label.grid(row=0, column=0, columnspan=2, sticky="ew")
        self.show("연결 안 됨", "gray")
        self.bind("<Escape>", lambda _event: self.stop())
        self.protocol("WM_DELETE_WINDOW", self.close)

    # ---- 표시 -----------------------------------------------------------
    def show(self, text, color):
        """맨 위 상태줄. gray=대기, green=구동 중, blue=정상 정지, red=문제."""
        background = {"gray": "#555555", "green": "#1b7f3b",
                      "blue": "#1f5fa8", "red": "#b3261e"}[color]
        self.status_label.configure(text=text, bg=background, fg="white")

    def log(self, text):
        line = f"{datetime.now():%H:%M:%S}  {text}\n"
        self.log_box.configure(state="normal")
        self.log_box.insert("end", line)
        self.log_box.see("end")
        self.log_box.configure(state="disabled")
        try:
            with LOG_PATH.open("a", encoding="utf-8") as file:
                file.write(f"{datetime.now():%Y-%m-%d} {line}")
        except OSError:
            pass    # 로그 파일을 못 써도 화면에는 남는다

    # ---- 연결 -----------------------------------------------------------
    def toggle_connection(self):
        if self.bus is not None:
            self.disconnect()
            self.show("연결 해제됨", "gray")
            return
        interface = self.interface.get()
        try:
            if interface == "gs_usb":
                prepare_libusb()
            self.bus = can.Bus(
                interface=interface, bitrate=CAN_BITRATE,
                channel=0 if interface == "gs_usb" else self.channel.get().strip())
        except Exception as exc:
            self.log(f"연결 실패: {type(exc).__name__}: {exc}")
            messagebox.showerror("연결 실패", f"{type(exc).__name__}: {exc}")
            return
        self.connect_button.configure(text="연결 해제")
        self.start_button.configure(state="normal")
        self.show("연결됨. 움직일 서보를 체크하고 시작하세요.", "gray")
        self.log("CAN 연결됨 (500 kbit/s)")

    def disconnect(self):
        self.stop()
        if self.runner is not None:
            self.runner.join(timeout=2)
        if self.bus is not None:
            self.bus.shutdown()
            self.bus = None
        self.connect_button.configure(text="연결")
        self.start_button.configure(state="disabled")

    # ---- 구동 -----------------------------------------------------------
    def start(self):
        if self.bus is None or (self.runner is not None and self.runner.is_alive()):
            return
        try:
            speed, duration = float(self.speed.get()), float(self.duration.get())
            if not 1 <= speed <= MAX_SPEED:
                raise ValueError(f"속도는 1~{MAX_SPEED} 사이여야 합니다.")
            if not 0 <= duration < float("inf"):
                raise ValueError("시간은 0 이상이어야 합니다.")
            ranges = {}
            for i in range(SERVO_COUNT):
                if self.enabled[i].get():
                    low, high = int(self.lows[i].get()), int(self.highs[i].get())
                    lo, hi = limits(i)
                    if not lo <= low < high <= hi:
                        raise ValueError(f"SRV{i + 1} 범위는 {lo}~{hi} 안에서 최소 < 최대여야 합니다.")
                    ranges[i] = (low, high)
            if not ranges:
                raise ValueError("움직일 서보를 하나 이상 체크하세요.")
        except ValueError as exc:
            messagebox.showerror("입력 확인", str(exc))
            return
        self.runner = LoadRunner(self.bus, ranges, speed, duration)
        self.runner.start()
        self.start_button.configure(state="disabled")
        names = ", ".join(f"SRV{i + 1}({lo}~{hi})" for i, (lo, hi) in ranges.items())
        limit = f"{duration:g}초 뒤 자동 정지" if duration else "시간 제한 없음"
        self.log(f"시작: {names}, {speed:g}도/초, {limit}")
        self.poll()

    def stop(self):
        if self.runner is not None:
            self.runner.stop_event.set()

    def poll(self):
        runner = self.runner
        alive = runner.is_alive()     # 먼저 확인해야 마지막 로그를 놓치지 않는다
        while not runner.events.empty():
            self.log(runner.events.get())
        uptime = "펌웨어 미지원" if runner.uptime is None else f"{runner.uptime}초"
        self.counters.set(f"보냄 {runner.sent} / ACK {runner.acked} / "
                          f"최대 ACK 간격 {runner.max_gap:.2f}초 / MCU 가동 {uptime}")
        if alive:
            left = (f"자동 정지까지 {max(0, runner.duration - runner.elapsed):.0f}초"
                    if runner.duration else "시간 제한 없음")
            self.show(f"구동 중 {runner.elapsed:.0f}초 ({left})", "green")
            self.after(100, self.poll)
            return
        self.show(f"정지: {runner.result}", "blue" if runner.normal_end else "red")
        self.log(f"정지 ({runner.elapsed:.1f}초): {runner.result}")
        self.log(f"  보냄 {runner.sent}, ACK {runner.acked}, 최대 ACK 간격 {runner.max_gap:.2f}초, "
                 f"마지막 명령 각도 {runner.angles}")
        if self.bus is not None:
            self.start_button.configure(state="normal")

    # ---- 측정 -----------------------------------------------------------
    def amps(self):
        return (float(self.reading.get()) - float(self.zero.get())) / SHUNT_MOHM

    def update_current(self, *_args):
        try:
            self.current.set(f"전류: {self.amps():.2f} A (6 V 전체 평균, 3.3 V 회로 포함)")
        except ValueError:
            self.current.set("전류: -")

    def record(self):
        try:
            amps = self.amps()
        except ValueError:
            messagebox.showerror("입력 확인", "영점과 측정값을 mV 숫자로 입력하세요.")
            return
        running = self.runner is not None and self.runner.is_alive()
        moving = ("+".join(f"SRV{i + 1}({lo}~{hi})"
                           for i, (lo, hi) in self.runner.ranges.items())
                  if running else "정지")
        try:
            is_new = not CSV_PATH.exists()
            with CSV_PATH.open("a", newline="", encoding="utf-8-sig" if is_new else "utf-8") as file:
                writer = csv.writer(file)
                if is_new:
                    writer.writerow(["시각", "구동 서보", "속도(도/초)", "영점(mV)",
                                     "측정값(mV)", "전류(A)", "메모"])
                writer.writerow([datetime.now().isoformat(sep=" ", timespec="seconds"),
                                 moving, self.runner.speed if running else 0,
                                 self.zero.get(), self.reading.get(), f"{amps:.3f}",
                                 self.note.get()])
        except OSError as exc:
            messagebox.showerror("기록 실패", f"엑셀에서 CSV를 열어 두었다면 닫으세요.\n{exc}")
            return
        self.current.set(f"기록됨: {amps:.2f} A ({moving})")

    def close(self):
        self.disconnect()
        self.destroy()


if __name__ == "__main__":
    App().mainloop()
