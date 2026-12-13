"""Six-slider CAN controller for the robot arm (standard ID 0x100, 500 kbit/s)."""

import os
import time
import tkinter as tk
from tkinter import messagebox, ttk

import can


CAN_ID = 0x100
CAN_ACK_ID = 0x101
CAN_BITRATE = 500_000
_libusb_dll_directory = None


def prepare_libusb():
    """Make the 64-bit libusb DLL from libusb-package visible to PyUSB."""
    global _libusb_dll_directory
    try:
        import libusb_package
    except ImportError as exc:
        raise RuntimeError("Install libusb-package in this Python environment") from exc
    library = libusb_package.get_library_path()
    if library is None:
        raise RuntimeError("libusb-package did not provide a libusb DLL")
    library_dir = str(library.parent)
    os.environ["PATH"] = library_dir + os.pathsep + os.environ.get("PATH", "")
    if hasattr(os, "add_dll_directory") and _libusb_dll_directory is None:
        _libusb_dll_directory = os.add_dll_directory(library_dir)


class ArmController(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("Robot Arm CAN Controller")
        self.resizable(False, False)
        self.bus = None

        connection = ttk.LabelFrame(self, text="UCAN connection", padding=10)
        connection.grid(row=0, column=0, padx=12, pady=(12, 6), sticky="ew")
        self.interface = tk.StringVar(value="gs_usb")
        self.channel = tk.StringVar(value="COM5")
        ttk.Label(connection, text="Firmware:").grid(row=0, column=0, sticky="w")
        self.interface_box = ttk.Combobox(
            connection, textvariable=self.interface, values=("gs_usb", "slcan"),
            state="readonly", width=10
        )
        self.interface_box.grid(row=0, column=1, padx=(6, 16))
        ttk.Label(connection, text="COM port (slcan only):").grid(row=0, column=2)
        ttk.Entry(connection, textvariable=self.channel, width=9).grid(
            row=0, column=3, padx=6
        )
        self.connect_button = ttk.Button(
            connection, text="Connect", command=self.toggle_connection
        )
        self.connect_button.grid(row=0, column=4, padx=(8, 0))

        sliders = ttk.LabelFrame(self, text="Angles (degrees)", padding=10)
        sliders.grid(row=1, column=0, padx=12, pady=6, sticky="ew")
        self.angles = []
        for index in range(6):
            minimum = 90 if index == 5 else 0
            angle = tk.IntVar(value=90)
            self.angles.append(angle)
            label = f"SRV{index + 1}" + (" gripper" if index == 5 else "")
            ttk.Label(sliders, text=label, width=13).grid(
                row=index, column=0, sticky="w", pady=3
            )
            tk.Scale(
                sliders, from_=minimum, to=180, orient="horizontal",
                variable=angle, length=330, resolution=1
            ).grid(row=index, column=1, sticky="ew", pady=3)

        controls = ttk.Frame(self, padding=(12, 6))
        controls.grid(row=2, column=0, sticky="ew")
        self.send_button = ttk.Button(
            controls, text="Send all angles", command=self.send_angles,
            state="disabled"
        )
        self.send_button.pack(side="left")
        self.status = tk.StringVar(value="Disconnected. Connect UCAN first.")
        ttk.Label(controls, textvariable=self.status).pack(side="left", padx=12)
        self.protocol("WM_DELETE_WINDOW", self.close)

    def toggle_connection(self):
        if self.bus is not None:
            self.bus.shutdown()
            self.bus = None
            self.send_button.configure(state="disabled")
            self.connect_button.configure(text="Connect")
            self.status.set("Disconnected")
            return

        interface = self.interface.get()
        channel = 0 if interface == "gs_usb" else self.channel.get().strip()
        if interface == "slcan" and not channel:
            self.status.set("Enter the COM port, such as COM5.")
            return
        try:
            if interface == "gs_usb":
                prepare_libusb()
            self.bus = can.Bus(
                interface=interface, channel=channel, bitrate=CAN_BITRATE
            )
        except Exception as exc:
            self.status.set(f"Connect failed: {exc}")
            messagebox.showerror("UCAN connection failed", f"{type(exc).__name__}: {exc}")
            return
        self.send_button.configure(state="normal")
        self.connect_button.configure(text="Disconnect")
        self.status.set("Connected at 500 kbit/s. Adjust sliders, then Send.")

    def send_angles(self):
        if self.bus is None:
            return
        values = [angle.get() for angle in self.angles]
        frame = can.Message(
            arbitration_id=CAN_ID, is_extended_id=False, data=values
        )
        try:
            self.bus.send(frame, timeout=2.0)
        except can.CanError as exc:
            self.status.set(f"Send failed: {exc}")
            return
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            try:
                reply = self.bus.recv(timeout=deadline - time.monotonic())
            except can.CanError as exc:
                self.status.set(f"Receive failed: {exc}")
                return
            if (reply is not None and reply.arbitration_id == CAN_ACK_ID and
                    not reply.is_extended_id and list(reply.data) == values):
                self.status.set("STM32 ACK: " + ", ".join(map(str, values)))
                return
        self.status.set("Sent, but no STM32 ACK (0x101) within 1 second")

    def close(self):
        if self.bus is not None:
            self.bus.shutdown()
        self.destroy()


if __name__ == "__main__":
    ArmController().mainloop()
