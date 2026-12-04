"""
Basic Tkinter GUI to send servo commands to the Arduino ServoController.

Command sent:  $SERVO,AAAA,BBBB,CCCC,DDDD,EEEE,FFFF,END#
Stop command:  $STOP#

Requires: pyserial  (pip install pyserial)
"""

import queue
import threading
import tkinter as tk
from tkinter import ttk

import serial
import serial.tools.list_ports

# ---------------- User settings ----------------
DEFAULT_BAUD = 115200
BAUD_CHOICES = ["9600", "19200", "38400", "57600", "115200", "230400"]
NUM_SERVOS = 6
PULSE_MIN = 500
PULSE_MAX = 2500
PULSE_DEFAULT = 1500
LIVE_SEND_INTERVAL_MS = 50   # minimum time between commands in live mode
# -----------------------------------------------


class ServoGui:
    def __init__(self, root):
        self.root = root
        self.root.title("Servo Controller")
        self.ser = None
        self.reader_thread = None
        self.rx_queue = queue.Queue()
        self.live_pending = False

        self.build_connection_frame()
        self.build_servo_frame()
        self.build_button_frame()
        self.build_log_frame()

        self.refresh_ports()
        self.update_preview()
        self.root.after(100, self.poll_rx_queue)
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)

    # ---------------- GUI layout ----------------
    def build_connection_frame(self):
        frame = ttk.LabelFrame(self.root, text="Connection")
        frame.pack(fill="x", padx=8, pady=4)

        ttk.Label(frame, text="Port:").grid(row=0, column=0, padx=4, pady=4)
        self.port_var = tk.StringVar()
        self.port_combo = ttk.Combobox(frame, textvariable=self.port_var, width=12)
        self.port_combo.grid(row=0, column=1, padx=4)
        ttk.Button(frame, text="Refresh", command=self.refresh_ports).grid(row=0, column=2, padx=4)

        ttk.Label(frame, text="Baud:").grid(row=0, column=3, padx=4)
        self.baud_var = tk.StringVar(value=str(DEFAULT_BAUD))
        ttk.Combobox(frame, textvariable=self.baud_var, values=BAUD_CHOICES, width=8).grid(row=0, column=4, padx=4)

        self.connect_btn = ttk.Button(frame, text="Connect", command=self.toggle_connection)
        self.connect_btn.grid(row=0, column=5, padx=4)

        self.status_var = tk.StringVar(value="Disconnected")
        ttk.Label(frame, textvariable=self.status_var).grid(row=0, column=6, padx=8)

    def build_servo_frame(self):
        frame = ttk.LabelFrame(self.root, text="Servos (pulse width in microseconds)")
        frame.pack(fill="x", padx=8, pady=4)

        self.enable_vars = []
        self.pulse_vars = []
        for i in range(NUM_SERVOS):
            enable_var = tk.BooleanVar(value=True)
            pulse_var = tk.IntVar(value=PULSE_DEFAULT)
            self.enable_vars.append(enable_var)
            self.pulse_vars.append(pulse_var)

            ttk.Checkbutton(frame, text=f"Servo {i + 1}", variable=enable_var,
                            command=self.on_value_changed).grid(row=i, column=0, sticky="w", padx=4)
            tk.Scale(frame, from_=PULSE_MIN, to=PULSE_MAX, orient="horizontal", length=350,
                     resolution=1, showvalue=False, variable=pulse_var,
                     command=lambda _v: self.on_value_changed()).grid(row=i, column=1, padx=4)
            spin = tk.Spinbox(frame, from_=PULSE_MIN, to=PULSE_MAX, increment=1, width=6,
                              textvariable=pulse_var, command=self.on_value_changed)
            spin.grid(row=i, column=2, padx=4)
            spin.bind("<Return>", lambda _e: self.on_value_changed())

    def build_button_frame(self):
        frame = ttk.Frame(self.root)
        frame.pack(fill="x", padx=8, pady=4)

        ttk.Button(frame, text="Send", command=self.send_servo_command).pack(side="left", padx=4)
        tk.Button(frame, text="STOP", bg="red", fg="white", width=8,
                  command=self.send_stop).pack(side="left", padx=4)
        ttk.Button(frame, text="All 1500", command=self.center_all).pack(side="left", padx=4)

        self.live_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(frame, text="Live send (on change)", variable=self.live_var).pack(side="left", padx=8)

        self.preview_var = tk.StringVar()
        ttk.Label(self.root, textvariable=self.preview_var, font=("Consolas", 10)).pack(fill="x", padx=12)

    def build_log_frame(self):
        frame = ttk.LabelFrame(self.root, text="Log")
        frame.pack(fill="both", expand=True, padx=8, pady=4)
        self.log_text = tk.Text(frame, height=10, width=70, font=("Consolas", 9))
        scroll = ttk.Scrollbar(frame, command=self.log_text.yview)
        self.log_text.configure(yscrollcommand=scroll.set)
        self.log_text.pack(side="left", fill="both", expand=True)
        scroll.pack(side="right", fill="y")
        ttk.Button(self.root, text="Clear log",
                   command=lambda: self.log_text.delete("1.0", "end")).pack(anchor="e", padx=8, pady=(0, 6))

    # ---------------- Helpers ----------------
    def log(self, text):
        self.log_text.insert("end", text + "\n")
        self.log_text.see("end")

    def get_pulse(self, i):
        """Read a pulse value, clamping bad / out of range input."""
        try:
            value = int(self.pulse_vars[i].get())
        except (tk.TclError, ValueError):
            value = PULSE_DEFAULT
        value = max(PULSE_MIN, min(PULSE_MAX, value))
        self.pulse_vars[i].set(value)
        return value

    def build_command(self):
        values = []
        for i in range(NUM_SERVOS):
            values.append(self.get_pulse(i) if self.enable_vars[i].get() else 0)
        return "$SERVO," + ",".join(f"{v:04d}" for v in values) + ",END#"

    def update_preview(self):
        self.preview_var.set(self.build_command())

    def on_value_changed(self):
        self.update_preview()
        if self.live_var.get() and not self.live_pending:
            # throttle live sending
            self.live_pending = True
            self.root.after(LIVE_SEND_INTERVAL_MS, self.live_send)

    def live_send(self):
        self.live_pending = False
        self.send_servo_command()

    def center_all(self):
        for var in self.pulse_vars:
            var.set(PULSE_DEFAULT)
        self.on_value_changed()

    # ---------------- Serial ----------------
    def refresh_ports(self):
        ports = [p.device for p in serial.tools.list_ports.comports()]
        self.port_combo["values"] = ports
        if ports and self.port_var.get() not in ports:
            self.port_var.set(ports[0])

    def toggle_connection(self):
        if self.ser is not None:
            self.disconnect()
            return
        port = self.port_var.get().strip()
        try:
            baud = int(self.baud_var.get())
        except ValueError:
            self.log("Invalid baud rate")
            return
        if not port:
            self.log("Select a COM port first")
            return
        try:
            self.ser = serial.Serial(port, baud, timeout=0.1)
        except serial.SerialException as e:
            self.log(f"Could not open {port}: {e}")
            self.ser = None
            return
        self.status_var.set(f"Connected {port} @ {baud}")
        self.connect_btn.configure(text="Disconnect")
        self.log(f"Connected to {port} at {baud} baud (Arduino may reset, wait ~2 s)")
        self.reader_thread = threading.Thread(target=self.reader_loop, args=(self.ser,), daemon=True)
        self.reader_thread.start()

    def disconnect(self):
        ser = self.ser
        self.ser = None
        if ser is not None:
            try:
                ser.close()
            except serial.SerialException:
                pass
        self.status_var.set("Disconnected")
        self.connect_btn.configure(text="Connect")
        self.log("Disconnected")

    def reader_loop(self, ser):
        while self.ser is ser:
            try:
                line = ser.readline()
            except (serial.SerialException, OSError, TypeError, AttributeError):
                if self.ser is ser:
                    self.rx_queue.put(None)   # connection lost
                break
            if line:
                self.rx_queue.put(line.decode(errors="replace").strip())

    def poll_rx_queue(self):
        while not self.rx_queue.empty():
            item = self.rx_queue.get()
            if item is None:
                if self.ser is not None:
                    self.log("Connection lost")
                    self.disconnect()
            else:
                self.log("RX: " + item)
        self.root.after(100, self.poll_rx_queue)

    def send(self, text):
        if self.ser is None:
            self.log("Not connected")
            return
        try:
            self.ser.write(text.encode("ascii"))
            self.log("TX: " + text)
        except serial.SerialException as e:
            self.log(f"Write failed: {e}")
            self.disconnect()

    def send_servo_command(self):
        self.send(self.build_command())

    def send_stop(self):
        self.send("$STOP#")

    def on_close(self):
        if self.ser is not None:
            self.disconnect()
        self.root.destroy()


def main():
    root = tk.Tk()
    ServoGui(root)
    root.mainloop()


if __name__ == "__main__":
    main()
