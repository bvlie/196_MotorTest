from __future__ import annotations

import time
import tkinter as tk
import tkinter.ttk as ttk
from tkinter.messagebox import showerror
from threading import Thread, Lock

from serial import Serial, SerialException
from serial.tools.list_ports import comports

S_OK = 0xAA
S_ERR = 0xFF
CMD_ROTATE = 0x20


def detached_callback(f):
    def wrapper(*args, **kwargs):
        Thread(target=f, args=args, kwargs=kwargs, daemon=True).start()
    return wrapper


class LockedSerial(Serial):
    _lock = Lock()

    def read(self, size=1) -> bytes:
        with self._lock:
            return super().read(size)

    def write(self, b: bytes, /) -> int:
        with self._lock:
            return super().write(b)

    def close(self):
        with self._lock:
            if self.is_open:
                return super().close()

    def transact(self, b: bytes) -> bytes:
        with self._lock:
            # Clear ESP-IDF boot/log bytes before sending command
            self.reset_input_buffer()

            super().write(b)
            super().flush()

            deadline = time.monotonic() + 2.0

            while time.monotonic() < deadline:
                reply = super().read(1)

                if reply == bytes([S_OK]) or reply == bytes([S_ERR]):
                    return reply

                # Ignore boot/log junk
                if reply:
                    continue

            return b""


class SerialPortal(tk.Toplevel):
    def __init__(self, parent: "App"):
        super().__init__(parent)
        self.parent = parent
        self.title("Connect Serial Port")
        self.resizable(False, False)

        self.parent.withdraw()

        ports = [d.device for d in comports()]
        if ports and not parent.port.get():
            parent.port.set(ports[0])

        ttk.Label(self, text="Select DevBoard port").pack(padx=12, pady=(12, 6))
        ttk.OptionMenu(self, parent.port, parent.port.get(), *ports).pack(
            padx=12, pady=6
        )
        ttk.Button(
            self,
            text="Connect",
            command=self.connect,
            default="active",
        ).pack(padx=12, pady=(6, 12))

        self.protocol("WM_DELETE_WINDOW", self.on_close)

    def connect(self):
        if not self.parent.port.get():
            showerror("Serial Error", "No serial port selected.")
            return

        self.parent.connect()

        if self.parent.ser is not None:
            self.destroy()
            self.parent.deiconify()

    def on_close(self):
        self.parent.destroy()


class App(tk.Tk):
    ser: LockedSerial | None

    def __init__(self):
        super().__init__()
        self.title("Motor Presets")
        self.resizable(False, False)

        self.ser = None
        self.port = tk.StringVar()
        self.motor = tk.IntVar(value=1)

        ttk.Label(self, text="Motor Rotation Preset").pack(padx=12, pady=(12, 0))

        self.motor_label = ttk.Label(
            self,
            text=self.preset_text(self.motor.get()),
        )
        self.motor_label.pack(padx=12, pady=(0, 4))

        self.motor_scale = tk.Scale(
            self,
            from_=1,
            to=6,
            orient="horizontal",
            length=300,
            variable=self.motor,
            command=self.on_motor_preset_change,
            resolution=1,
            showvalue=True,
        )
        self.motor_scale.pack(padx=12, pady=(0, 8))

        ttk.Button(
            self,
            text="Run Motor Preset",
            command=self.run_motor_preset,
        ).pack(padx=12, pady=6)

        ttk.Button(
            self,
            text="Send Invalid",
            command=self.send_invalid,
        ).pack(padx=12, pady=6)

        # Direct motor control
        ttk.Label(self, text="Direct Motor Control").pack(padx=12, pady=(8, 0))
        ctl_frame = ttk.Frame(self)
        ctl_frame.pack(padx=12, pady=(0, 8))

        ttk.Button(ctl_frame, text="Start M1", command=self.start_m1).grid(row=0, column=0, padx=4)
        ttk.Button(ctl_frame, text="Stop M1", command=self.stop_m1).grid(row=0, column=1, padx=4)
        ttk.Button(ctl_frame, text="Start M2", command=self.start_m2).grid(row=1, column=0, padx=4, pady=4)
        ttk.Button(ctl_frame, text="Stop M2", command=self.stop_m2).grid(row=1, column=1, padx=4, pady=4)

        ttk.Button(
            self,
            text="Disconnect",
            command=self.disconnect,
            default="active",
        ).pack(padx=12, pady=(6, 12))

        self.protocol("WM_DELETE_WINDOW", self.on_close)

        SerialPortal(self)

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.on_close()

    def connect(self):
        try:
            if self.ser is not None and self.ser.is_open:
                self.ser.close()

            self.ser = LockedSerial(
                self.port.get(),
                9600,
                timeout=0.1,
                write_timeout=1,
            )

            # Opening serial can reset ESP32 and create boot text.
            time.sleep(1.5)
            self.ser.reset_input_buffer()

        except SerialException as e:
            self.ser = None
            showerror("Serial Error", f"Failed to connect:\n{e}")

    def write(self, b: bytes):
        if self.ser is None or not self.ser.is_open:
            self.after(
                0,
                lambda: showerror(
                    "Serial Error",
                    "Not connected to a serial device.",
                ),
            )
            return

        try:
            reply = self.ser.transact(b)

            if not reply:
                msg = "No valid response received from the device (timeout)."
                self.after(0, lambda msg=msg: showerror("Serial Error", msg))
            elif reply == bytes([S_ERR]):
                msg = "The device reported an invalid command."
                self.after(0, lambda msg=msg: showerror("Device Error", msg))
            elif reply != bytes([S_OK]):
                msg = f"Unexpected device response: {reply!r}"
                self.after(0, lambda msg=msg: showerror("Serial Error", msg))

        except SerialException as e:
            msg = f"Write failed:\n{e}"
            self.after(0, lambda msg=msg: showerror("Serial Error", msg))

    def preset_text(self, preset: int) -> str:
        if preset == 1:
            return "Preset 1: 1/3 big gear rotation"
        if preset == 2:
            return "Preset 2: 2/3 big gear rotation"
        if preset == 3:
            return "Preset 3: 1 full big gear rotation"
        if preset == 4:
            return "Preset 4: 1 1/3 big gear rotations"
        if preset == 5:
            return "Preset 5: 1 2/3 big gear rotations"
        if preset == 6:
            return "Preset 6: 2 full big gear rotations"
        return f"Preset {preset}"

    def on_motor_preset_change(self, _value=None):
        preset = self.motor.get()
        self.motor_label.config(text=self.preset_text(preset))

    @detached_callback
    def run_motor_preset(self):
        preset = self.motor.get()
        self.write(bytes([CMD_ROTATE, preset]))

    @detached_callback
    def send_invalid(self):
        self.write(bytes([0xF0]))

    @detached_callback
    def start_m1(self):
        self.write(b"1")

    @detached_callback
    def stop_m1(self):
        self.write(b"2")

    @detached_callback
    def start_m2(self):
        self.write(b"3")

    @detached_callback
    def stop_m2(self):
        self.write(b"4")

    def disconnect(self, reopen=True):
        try:
            if self.ser is not None and self.ser.is_open:
                self.ser.close()
        except SerialException:
            pass

        self.ser = None

        if reopen and self.winfo_exists():
            SerialPortal(self)

    def on_close(self):
        self.disconnect(reopen=False)
        self.destroy()


if __name__ == "__main__":
    with App() as app:
        app.mainloop()