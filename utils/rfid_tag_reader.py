#!/usr/bin/env python3
"""Promag GP30 RFID reader - desktop UI (Windows, Linux, macOS).

Install:  pip install pyserial        (Tkinter comes with the python.org installer)
Run:      python gp30_gui.py

Frame from the reader: STX(0x02) + 10 hex chars + CR LF + ETX(0x03), 9600 8N1.
The big number is the low 32 bits of the tag (last 8 hex characters) in decimal.
"""
import queue
import re
import sys
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk

import serial
from serial.tools import list_ports

BAUD = 9600
STX, ETX = 0x02, 0x03
DATA_LEN = 10                       # 10 hex characters: 1 byte + 32-bit ID
MAX_FRAME = DATA_LEN + 4            # data + CR/LF slack
HISTORY_MAX = 200
PORT_SCAN_MS = 1500                 # how often the port list is refreshed
POLL_MS = 40                        # how often the UI checks for new tags
HEX_CHARS = frozenset("0123456789abcdefABCDEF")

GREEN, RED, GREY = "#0a7d2c", "#b00020", "#666666"


def parse_tag(text):
    """Return (hex, low32, full40) or None if the data is malformed."""
    text = text.strip()
    if len(text) != DATA_LEN or not set(text) <= HEX_CHARS:
        return None
    return text.upper(), int(text[-8:], 16), int(text, 16)


def _port_key(device):
    """Sort COM2 before COM10."""
    m = re.search(r"(\d+)$", device)
    return re.sub(r"\d+$", "", device), int(m.group(1)) if m else 0


class FrameReader(threading.Thread):
    """Owns reading from the open port; posts events to a queue.

    Events: ("tag", hex, low32, full40, t) | ("bad", text) | ("error", message)
    """

    def __init__(self, ser, events):
        super().__init__(name="gp30-reader", daemon=True)
        self.ser = ser
        self.events = events
        self._halt = threading.Event()      # not "_stop": Thread uses that name

    def stop(self):
        self._halt.set()

    def run(self):
        buf = bytearray()
        in_frame = False
        try:
            while not self._halt.is_set():
                for b in self.ser.read(64):         # waits up to the port timeout
                    if b == STX:
                        buf.clear()
                        in_frame = True
                    elif b == ETX and in_frame:
                        in_frame = False
                        text = bytes(buf).decode("ascii", errors="replace")
                        tag = parse_tag(text)
                        if tag:
                            self.events.put(("tag", *tag, time.time()))
                        else:
                            self.events.put(("bad", text.strip()))
                    elif in_frame:
                        buf.append(b)
                        if len(buf) > MAX_FRAME:    # no end byte: give up on it
                            buf.clear()
                            in_frame = False
                            self.events.put(("bad", "(no end byte)"))
        except (serial.SerialException, OSError) as e:
            if not self._halt.is_set():
                self.events.put(("error", str(e)))


class App:
    def __init__(self, root):
        self.root = root
        root.title("GP30 RFID Reader")
        root.minsize(580, 600)

        self.ser = None
        self.reader = None
        self.events = queue.Queue()
        self.count = 0
        self.bad = 0
        self.last_value = None
        self._port_items = []               # [(device, label)]
        self._note = ""                     # sticky message, e.g. "Connection lost"
        self._flash_job = None

        self._build_ui()
        self._update_buttons()
        self._idle_status()
        self.refresh_ports()
        self.poll_events()
        root.protocol("WM_DELETE_WINDOW", self.on_close)

    # ---------------------------------------------------------------- UI
    def _build_ui(self):
        style = ttk.Style()
        for theme in ("vista", "clam"):
            if theme in style.theme_names():
                style.theme_use(theme)
                break
        style.configure("Big.TLabel", font=("Segoe UI", 44, "bold"))
        style.configure("BigOn.TLabel", font=("Segoe UI", 44, "bold"), foreground=GREEN)
        style.configure("Cap.TLabel", foreground=GREY)
        style.configure("Val.TLabel", font=("Consolas", 11))
        style.configure("Treeview", rowheight=22)

        outer = ttk.Frame(self.root, padding=12)
        outer.pack(fill="both", expand=True)
        outer.columnconfigure(0, weight=1)
        outer.rowconfigure(2, weight=1)

        # connection bar
        conn = ttk.LabelFrame(outer, text="Connection", padding=8)
        conn.grid(row=0, column=0, sticky="ew")
        conn.columnconfigure(1, weight=1)
        ttk.Label(conn, text="Port").grid(row=0, column=0, padx=(0, 8))
        self.port_var = tk.StringVar()
        self.port_box = ttk.Combobox(conn, textvariable=self.port_var, state="readonly")
        self.port_box.grid(row=0, column=1, sticky="ew")
        self.port_box.bind("<<ComboboxSelected>>", lambda e: self._update_buttons())
        self.btn_connect = ttk.Button(conn, text="Connect", width=12,
                                      command=self.toggle_connection)
        self.btn_connect.grid(row=0, column=2, padx=(8, 0))
        ttk.Label(conn, text=f"{BAUD} baud, 8N1", style="Cap.TLabel").grid(
            row=0, column=3, padx=(10, 0))

        # last tag
        card = ttk.LabelFrame(outer, text="Last tag", padding=12)
        card.grid(row=1, column=0, sticky="ew", pady=10)
        card.columnconfigure(0, weight=1)
        ttk.Label(card, text="Low 32-bit ID (decimal)", style="Cap.TLabel").grid(
            row=0, column=0, sticky="w")
        self.value_var = tk.StringVar(value="—")
        self.value_lbl = ttk.Label(card, textvariable=self.value_var, style="Big.TLabel")
        self.value_lbl.grid(row=1, column=0, sticky="w")

        self.hex_var = tk.StringVar(value="—")
        self.full_var = tk.StringVar(value="—")
        self.count_var = tk.StringVar(value="0")
        self.time_var = tk.StringVar(value="—")
        details = ttk.Frame(card)
        details.grid(row=2, column=0, sticky="ew", pady=(8, 0))
        rows = [("Hex (full)", self.hex_var),
                ("Full 40-bit decimal", self.full_var),
                ("Frames received", self.count_var),
                ("Last read", self.time_var)]
        for i, (name, var) in enumerate(rows):
            ttk.Label(details, text=name, style="Cap.TLabel").grid(
                row=i, column=0, sticky="w", padx=(0, 16))
            ttk.Label(details, textvariable=var, style="Val.TLabel").grid(
                row=i, column=1, sticky="w")

        btns = ttk.Frame(card)
        btns.grid(row=3, column=0, sticky="w", pady=(10, 0))
        ttk.Button(btns, text="Copy value", command=self.copy_value).pack(side="left")
        ttk.Button(btns, text="Clear", command=self.clear).pack(side="left", padx=(8, 0))

        # history
        hist = ttk.LabelFrame(outer, text="History (newest first)", padding=8)
        hist.grid(row=2, column=0, sticky="nsew")
        hist.columnconfigure(0, weight=1)
        hist.rowconfigure(0, weight=1)
        cols = ("n", "time", "hex", "low32")
        self.tree = ttk.Treeview(hist, columns=cols, show="headings", height=8)
        for col, text, width, anchor in (("n", "#", 50, "e"), ("time", "Time", 90, "center"),
                                         ("hex", "Hex", 140, "center"),
                                         ("low32", "Low 32-bit decimal", 160, "e")):
            self.tree.heading(col, text=text)
            self.tree.column(col, width=width, anchor=anchor)
        self.tree.grid(row=0, column=0, sticky="nsew")
        sb = ttk.Scrollbar(hist, orient="vertical", command=self.tree.yview)
        sb.grid(row=0, column=1, sticky="ns")
        self.tree.configure(yscrollcommand=sb.set)

        # status bar
        self.status_var = tk.StringVar()
        self.status_lbl = ttk.Label(outer, textvariable=self.status_var)
        self.status_lbl.grid(row=3, column=0, sticky="w", pady=(8, 0))

    def set_status(self, text, color=GREY):
        self.status_var.set(text)
        self.status_lbl.configure(foreground=color)

    def _idle_status(self):
        if self._note:
            self.set_status(self._note, RED)
        elif not self._port_items:
            self.set_status("No serial ports found - plug in the adapter")
        else:
            self.set_status("Disconnected")

    def _update_buttons(self):
        connected = self.ser is not None
        self.btn_connect.configure(
            text="Disconnect" if connected else "Connect",
            state="normal" if (connected or self.selected_device()) else "disabled")
        self.port_box.configure(state="disabled" if connected else "readonly")

    # ------------------------------------------------------------- ports
    def selected_device(self):
        label = self.port_var.get()
        for dev, lab in self._port_items:
            if lab == label:
                return dev
        return None

    def refresh_ports(self):
        """Like the Arduino IDE: only ports that exist right now are listed."""
        if self.ser is None:
            try:
                ports = sorted(list_ports.comports(), key=lambda p: _port_key(p.device))
            except Exception:
                ports = []
            items = [(p.device, f"{p.device} - {p.description}") for p in ports]
            if items != self._port_items:
                current = self.selected_device()
                self._port_items = items
                self.port_box["values"] = [label for _, label in items]
                keep = next((lab for dev, lab in items if dev == current), None)
                self.port_var.set(keep or (items[0][1] if items else ""))
                self._update_buttons()
                self._idle_status()
        self.root.after(PORT_SCAN_MS, self.refresh_ports)

    # -------------------------------------------------------- connection
    def toggle_connection(self):
        if self.ser is None:
            self.connect()
        else:
            self.disconnect()

    def connect(self):
        dev = self.selected_device()
        if not dev:
            return
        self._note = ""
        try:
            ser = serial.Serial(dev, BAUD, bytesize=serial.EIGHTBITS,
                                parity=serial.PARITY_NONE, stopbits=serial.STOPBITS_ONE,
                                timeout=0.2)
            ser.reset_input_buffer()
        except (serial.SerialException, OSError, ValueError) as e:
            hint = ""
            if isinstance(e, PermissionError) or any(
                    w in str(e).lower() for w in ("denied", "busy", "in use")):
                hint = ("\n\nThe port is probably in use by another program (Arduino IDE, "
                        "PuTTY, another copy of this app). Close it and try again.")
            messagebox.showerror("Cannot open port", f"{dev}: {e}{hint}")
            self._note = f"Could not open {dev}"
            self._idle_status()
            return
        self.ser = ser
        self.events = queue.Queue()
        self.reader = FrameReader(ser, self.events)
        self.reader.start()
        self.set_status(f"Connected to {dev} @ {BAUD} baud - present a tag", GREEN)
        self._update_buttons()

    def disconnect(self, note=""):
        reader, ser = self.reader, self.ser
        self.reader = self.ser = None
        if reader:
            reader.stop()
            reader.join(timeout=1.5)
        if ser:
            try:
                ser.close()
            except (serial.SerialException, OSError):
                pass
        self._note = note
        self._update_buttons()
        self._idle_status()

    # ------------------------------------------------------------- tags
    def poll_events(self):
        try:
            while True:
                ev = self.events.get_nowait()
                if ev[0] == "tag":
                    self.on_tag(*ev[1:])
                elif ev[0] == "bad":
                    self.bad += 1
                    self._update_stats()
                elif ev[0] == "error":
                    self.disconnect(f"Connection lost: {ev[1]}")
                    break
        except queue.Empty:
            pass
        self.root.after(POLL_MS, self.poll_events)

    def on_tag(self, hex_id, low32, full40, t):
        self.count += 1
        self.last_value = low32
        stamp = time.strftime("%H:%M:%S", time.localtime(t))
        self.value_var.set(str(low32))
        self.hex_var.set(hex_id)
        self.full_var.set(str(full40))
        self.time_var.set(stamp)
        self._update_stats()
        self.tree.insert("", 0, values=(self.count, stamp, hex_id, low32))
        rows = self.tree.get_children()
        if len(rows) > HISTORY_MAX:
            self.tree.delete(*rows[HISTORY_MAX:])
        self._flash()

    def _update_stats(self):
        self.count_var.set(f"{self.count}" + (f"   ({self.bad} malformed)" if self.bad else ""))

    def _flash(self):
        if self._flash_job:
            self.root.after_cancel(self._flash_job)
        self.value_lbl.configure(style="BigOn.TLabel")
        self._flash_job = self.root.after(
            500, lambda: self.value_lbl.configure(style="Big.TLabel"))

    def copy_value(self):
        if self.last_value is not None:
            self.root.clipboard_clear()
            self.root.clipboard_append(str(self.last_value))

    def clear(self):
        self.count = self.bad = 0
        self.last_value = None
        self.value_var.set("—")
        self.hex_var.set("—")
        self.full_var.set("—")
        self.time_var.set("—")
        self.count_var.set("0")
        self.tree.delete(*self.tree.get_children())

    def on_close(self):
        self.disconnect()
        self.root.destroy()


def main():
    if sys.platform == "win32":
        try:                                # sharp text on high-DPI screens
            import ctypes
            ctypes.windll.shcore.SetProcessDpiAwareness(1)
        except Exception:
            pass
    root = tk.Tk()
    App(root)
    root.mainloop()


if __name__ == "__main__":
    main()