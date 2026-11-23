"""Windows hold-to-run controller for the motor-only bench sketch."""
import time
import tkinter as tk
from tkinter import ttk

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    raise SystemExit("Install first: py -m pip install pyserial")


def format_speed(line):
    kind, total, delta, elapsed_ms = line.split(b",")
    if kind != b"P":
        raise ValueError("Not a SPEED report")
    total, delta, elapsed_ms = map(int, (total, delta, elapsed_ms))
    if not (0 <= total <= 0xFFFFFFFF and 0 <= delta <= 0xFFFFFFFF
            and 0 < elapsed_ms <= 0xFFFFFFFF):
        raise ValueError("Bad SPEED report")
    motor_rpm = delta * 5000 / elapsed_ms  # 12 SPEED pulses per motor revolution.
    return (f"累積パルス：{total:,}\n"
            f"モーター：{motor_rpm:.0f} rpm　出力軸（1:50）：{motor_rpm / 50:.2f} rpm")


class BenchController:
    def __init__(self, root):
        self.root = root
        self.link = None
        self.verified = self.enabled = False
        self.keys = set()
        self.buffer = b""
        self.speed_enabled = False
        self.last_speed_at = None
        self.deadline = self.last_tick = time.monotonic()
        root.title("Pico モーター単体・正逆回転テスト")
        frame = ttk.Frame(root, padding=16)
        frame.pack(fill="both", expand=True)
        ttk.Label(frame, text="モーター単体専用：リミットスイッチ無効").pack(anchor="w")
        row = ttk.Frame(frame)
        row.pack(anchor="w", pady=10)
        self.port = ttk.Combobox(row, width=12, state="readonly")
        self.port.pack(side="left")
        for label, callback in (("一覧更新", self.refresh), ("接続", self.connect),
                                ("切断", self.disconnect)):
            ttk.Button(row, text=label, command=callback).pack(side="left")
        ttk.Button(frame, text="操作を有効にする", command=self.enable).pack(anchor="w")
        ttk.Label(frame, text="F：CN2 1番側　R：CN2 2番側\n"
                  "押している間だけ回転指令（最大10秒）。離すと停止指令。\n"
                  "次の操作は停止後5秒待ち、キーを押し直す。Esc：操作無効。",
                  justify="left").pack(anchor="w", pady=10)
        self.status = tk.StringVar(value="未接続")
        ttk.Label(frame, textvariable=self.status, wraplength=480).pack(anchor="w")
        self.speed = tk.StringVar(value="SPEED：未接続")
        ttk.Label(frame, textvariable=self.speed, justify="left").pack(anchor="w", pady=(8, 0))
        root.bind("<KeyPress>", self.press)
        root.bind("<KeyRelease>", self.release)
        root.bind("<FocusOut>", lambda _: root.after_idle(self.check_focus))
        root.protocol("WM_DELETE_WINDOW", self.close)
        self.refresh()
        root.after(50, self.tick)

    def refresh(self):
        ports = [p.device for p in list_ports.comports()]
        self.port["values"] = ports
        if self.port.get() not in ports:
            self.port.set(ports[0] if ports else "")

    def connect(self):
        self.disconnect()
        if not self.port.get():
            self.status.set("PicoをUSBでつなぎ、COMポートを選んでください。")
            return
        try:
            self.link = serial.Serial(self.port.get(), 115200, timeout=0, write_timeout=0.1)
        except (OSError, serial.SerialException) as error:
            self.status.set(f"接続失敗：シリアルモニターを閉じてください。 {error}")
            return
        self.buffer = b""
        self.deadline = time.monotonic() + 5
        self.status.set("単体テスト用スケッチの応答を確認中…")

    def disarm(self):
        self.enabled = False
        if self.link and self.verified:
            try:
                self.link.write(b"BX\n")
            except (OSError, serial.SerialException):
                pass  # Pico stops on timeout if the stop command cannot arrive.

    def disconnect(self, message="未接続"):
        self.disarm()
        if self.link:
            try:
                self.link.close()
            except (OSError, serial.SerialException):
                pass
        self.link = None
        self.verified = False
        self.speed_enabled = False
        self.last_speed_at = None
        self.speed.set("SPEED：未接続")
        self.status.set(message)

    def enable(self):
        if not self.verified:
            self.status.set("先に単体テスト用スケッチの入ったPicoへ接続してください。")
        elif self.keys:
            self.status.set("FとRを離してから有効にしてください。")
        else:
            self.root.focus_set()
            self.enabled = True
            self.send_current()
            if self.enabled:
                self.status.set("操作有効：FかRを押してください。")

    def press(self, event):
        key = event.keysym.lower()
        if key in ("f", "r"):
            self.keys.add(key)
        elif key == "escape":
            self.disarm()
            self.status.set("停止指令・操作無効")

    def release(self, event):
        key = event.keysym.lower()
        if key in ("f", "r"):
            self.keys.discard(key)
            self.send_current()

    def check_focus(self):
        if self.root.focus_displayof() is None:
            self.keys.clear()
            if self.enabled:
                self.disarm()
                self.status.set("画面が切り替わったため操作無効")

    def send_current(self):
        if not (self.link and self.verified):
            return
        self.check_focus()
        command = b"BX\n"
        if self.enabled:
            command = {frozenset(): b"BS\n", frozenset({"f"}): b"BF\n",
                       frozenset({"r"}): b"BR\n"}.get(frozenset(self.keys), b"BX\n")
        try:
            self.link.write(command)
        except (OSError, serial.SerialException) as error:
            self.disconnect(f"通信エラー：{error}")

    def read_reports(self, now):
        self.buffer += self.link.read(512)
        if len(self.buffer) > 1024:
            self.buffer = b""
            return
        while b"\n" in self.buffer:
            line, self.buffer = self.buffer.split(b"\n", 1)
            line = line.rstrip(b"\r")
            if not self.verified and line in (b"BENCH_HOLD_V1", b"BENCH_SPEED_V2"):
                self.verified = True
                self.speed_enabled = line == b"BENCH_SPEED_V2"
                self.last_speed_at = now if self.speed_enabled else None
                self.speed.set("SPEED：受信待ち" if self.speed_enabled else
                               "SPEED：旧スケッチでは表示できません")
                self.status.set("接続済み。「操作を有効にする」を押してください。")
            elif self.speed_enabled and line.startswith(b"P,"):
                try:
                    display = format_speed(line)
                except ValueError:
                    continue
                self.speed.set(display)
                self.last_speed_at = now
        if self.last_speed_at is not None and now - self.last_speed_at > 2:
            self.speed.set("SPEED：データの更新が途絶えました")

    def tick(self):
        now = time.monotonic()
        if self.enabled and now - self.last_tick > 0.2:
            self.disarm()
            self.status.set("操作画面の応答が途切れたため操作無効")
        self.last_tick = now
        if self.link:
            try:
                if not self.verified:
                    if now >= self.deadline:
                        self.disconnect("Picoの応答なし。単体テスト用スケッチを確認してください。")
                    else:
                        self.link.write(b"B?\n")
                else:
                    self.send_current()
                if self.link:
                    self.read_reports(now)
            except (OSError, serial.SerialException) as error:
                self.disconnect(f"通信エラー：{error}")
        self.root.after(50, self.tick)

    def close(self):
        self.disconnect()
        self.root.destroy()


if __name__ == "__main__":
    app = tk.Tk()
    BenchController(app)
    app.mainloop()
