#!/usr/bin/env python3
"""Promag GP30 RFID reader - desktop UI (Windows, Linux, macOS).

Install:  pip install pyserial        (Tkinter comes with the python.org installer)
Run:      python rfid_tag_reader.py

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
POLL_MS = 40                        # how often the UI checks for new tag 
HEX_CHARS = frozenset("0123456789abcdefABCDEF")

GREEN, RED, AMBER, GREY = "#0a7d2c", "#b00020", "#b26a00", "#666666"

LOGO_PNG_B64 = (
    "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"
)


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
    rx_bytes counts every byte received, valid or not (used by POST to tell
    "silence" from "garbage").
    """

    def __init__(self, ser, events):
        super().__init__(name="gp30-reader", daemon=True)
        self.ser = ser
        self.events = events
        self.rx_bytes = 0
        self._halt = threading.Event()      # not "_stop": Thread uses that name

    def stop(self):
        self._halt.set()

    def run(self):
        buf = bytearray()
        in_frame = False
        try:
            while not self._halt.is_set():
                data = self.ser.read(64)            # waits up to the port timeout
                self.rx_bytes += len(data)
                for b in data:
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
        root.minsize(600, 700)

        self.ser = None
        self.reader = None
        self.device = None                  # port name while connected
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

        # header with logo
        header = tk.Frame(self.root, bg="white")
        header.pack(fill="x")
        try:
            self.logo_img = tk.PhotoImage(data=LOGO_PNG_B64)    # keep a reference
            tk.Label(header, image=self.logo_img, bg="white").pack(
                side="left", padx=(14, 12), pady=8)
        except tk.TclError:
            pass                                                # app works without it
        titles = tk.Frame(header, bg="white")
        titles.pack(side="left")
        tk.Label(titles, text="RFID Tag Reader", font=("Segoe UI", 16, "bold"),
                 bg="white", fg="#222222").pack(anchor="w")
        tk.Label(titles, text="Promag GP30  -  serial ASCII", font=("Segoe UI", 10),
                 bg="white", fg=GREY).pack(anchor="w")
        tk.Frame(self.root, height=1, bg="#d0d0d0").pack(fill="x")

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
        self.value_var = tk.StringVar(value="--------")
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
        self.device = dev
        self.events = queue.Queue()
        self.reader = FrameReader(ser, self.events)
        self.reader.start()
        self.set_status(f"Connected to {dev} @ {BAUD} baud", GREEN)
        self._update_buttons()              # opening a port proves little: verify it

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
        self.device = None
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
        self.value_var.set("--------")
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