#!/usr/bin/env python3
"""Station Workflow Tool - desktop app (Windows / Linux).

Install:  pip install pyserial        (Tkinter comes with the python.org installer)
Run:      python station_tool.py

What it does
  1. Station Map tab   - open a map file; every node gets THREE boxes (3-tag solution):
                         Station code / Forward stop / Reverse stop.
                         Click a box, press Scan, present the card. Save the result as a
                         station map (JSON) and reopen / edit it later.
  2. Workflow Generator - open a workflow file; every command that carries stationCode /
                         stopCode gets the codes of its destination node:
                             stationCode = the node's Station code (same for both directions)
                             stopCode    = Forward stop  if direction is "forward"
                                           Reverse stop  if direction is "reverse"/"backward"
                         The updated workflow is saved as a NEW file.
  3. Tag Reader tab    - live view of every card the reader sees.

Card rule (enforced while scanning and again before export)
  - every card can be used once: no card on two nodes, and the three codes of a node differ

Card value = low 32 bits of the tag (last 8 hex characters) in decimal, same as the workflow files.
Readers (pick in the header): Promag GP30 = STX + 10 hex + CR LF + ETX ; EM-18 = 10 hex + 2 hex XOR checksum. Both 9600 8N1.
"""
import copy
import json
import os
import queue
import re
import sys
import threading
import time
import tkinter as tk
from tkinter import filedialog, messagebox, simpledialog, ttk
from tkinter import font as tkfont

import serial
from serial.tools import list_ports

# ------------------------------------------------------------------ reader constants
STX, ETX = 0x02, 0x03
DATA_LEN = 10                       # 10 hex characters: 1 byte + 32-bit ID
MAX_FRAME = DATA_LEN + 4            # data + CR/LF slack
EM18_FRAME = DATA_LEN + 2           # EM-18: 10 data chars + 2 checksum chars, no delimiters
EM18_GAP = 0.1                      # silence (s) that marks a frame boundary on the EM-18

# Selectable readers. "framing": "stx" = STX + data + CR LF + ETX ; "plain12" = 12 chars, XOR checksum
DEVICES = {
    "Promag GP30": dict(baud=9600, framing="stx", note="RS232 level, 12 V"),
    "EM-18":       dict(baud=9600, framing="plain12", note="TTL 5 V level, 5 V"),
}
DEFAULT_DEVICE = "Promag GP30"
HISTORY_MAX = 200
PORT_SCAN_MS = 1500                 # how often the port list is refreshed
POLL_MS = 40                        # how often the UI checks for new tags
HEX_CHARS = frozenset("0123456789abcdefABCDEF")
MAX_CODE = 0xFFFFFFFF               # low-32 decimal can never exceed this

# ------------------------------------------------------------------ look
BG = "#F3F5FA"
CARD = "#FFFFFF"
BORDER = "#DDE2EE"
TEXT = "#111827"
MUTED = "#6B7280"
ACCENT = "#4F46E5"
ACCENT_DARK = "#4338CA"
ACCENT_SOFT = "#E0E7FF"
GREEN = "#16A34A"
GREEN_DARK = "#15803D"
GREEN_SOFT = "#DCFCE7"
AMBER = "#D97706"
AMBER_DARK = "#B45309"
AMBER_SOFT = "#FEF3C7"
RED = "#DC2626"
RED_DARK = "#B91C1C"
RED_SOFT = "#FEE2E2"
CELL = "#F3F5FA"
DIS_BG, DIS_FG = "#E5E8F0", "#9CA3AF"

FONT = ("Segoe UI", 10)             # replaced by init_fonts() with what the machine has
FONT_B = ("Segoe UI", 10, "bold")
FONT_S = ("Segoe UI", 9)
FONT_H = ("Segoe UI", 16, "bold")
FONT_MONO = ("Consolas", 12, "bold")
FONT_BIG = ("Consolas", 30, "bold")

# ------------------------------------------------------------------ station map fields
FIELDS = ("station", "fwd_stop", "rev_stop")
FIELD_LABEL = {"station": "Station code", "fwd_stop": "Forward stop code",
               "rev_stop": "Reverse stop code"}
FIELD_HEAD = {"station": "STATION CODE", "fwd_stop": "FORWARD STOP", "rev_stop": "REVERSE STOP"}
JSON_KEY = {"station": "stationCode", "fwd_stop": "forwardStopCode", "rev_stop": "reverseStopCode"}
FORWARD_WORDS = ("forward",)
REVERSE_WORDS = ("reverse", "backward")     # both use the Reverse stop

LOGO_PNG_B64 = (
    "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"
)



# ====================================================================== LOGIC (no UI here)
class MapFileError(Exception):
    """A file could not be used; the message is shown to the user as is."""


def parse_tag(text):
    """Return (hex, low32, full40) or None if the data is malformed."""
    text = text.strip()
    if len(text) != DATA_LEN or not set(text) <= HEX_CHARS:
        return None
    return text.upper(), int(text[-8:], 16), int(text, 16)


def parse_em18(text):
    """EM-18 frame: 10 hex data chars + 2 hex checksum (XOR of the 5 data bytes).
    Return (hex, low32, full40) or None if malformed / checksum wrong."""
    text = text.strip()
    if len(text) != EM18_FRAME or not set(text) <= HEX_CHARS:
        return None
    x = 0
    for i in range(0, DATA_LEN, 2):
        x ^= int(text[i:i + 2], 16)
    if x != int(text[DATA_LEN:], 16):
        return None
    return parse_tag(text[:DATA_LEN])


def base_map_name(location_detail):
    """'GarudaTest-1' -> 'GarudaTest'. Only a trailing -<number> is dropped."""
    return re.sub(r"\s*-\s*\d+\s*$", "", (location_detail or "").strip())


def _as_int(v):
    if isinstance(v, bool):
        return None
    if isinstance(v, int):
        return v
    if isinstance(v, str) and re.fullmatch(r"-?\d+", v.strip()):
        return int(v)
    return None


def load_json_file(path):
    try:
        with open(path, "r", encoding="utf-8-sig") as f:
            return json.load(f)
    except OSError as e:
        raise MapFileError(f"Cannot read the file: {e}")
    except ValueError as e:                     # JSONDecodeError / UnicodeDecodeError
        raise MapFileError(f"The file is not valid JSON: {e}")


def write_json_atomic(path, data):
    """Write to a temp file first so a failed save never leaves a half-written file."""
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=2, ensure_ascii=False)
        f.write("\n")
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, path)


class StationMap:
    """The buffer: nodes of one map, each with three codes (see FIELDS)."""

    def __init__(self, name, source="", nodes=None):
        self.name = name                        # map name without the -<number> suffix
        self.source = source                    # location_Detail exactly as in the map file
        self.nodes = nodes or []                # {"id", "name", + one key per FIELDS entry}
        self.notes = []

    def node(self, node_id):
        for n in self.nodes:
            if n["id"] == node_id:
                return n
        return None

    def slots(self):
        return [(n["id"], f) for n in self.nodes for f in FIELDS]

    def get(self, slot):
        return self.node(slot[0])[slot[1]]

    def describe(self, slot):
        return f"{self.node(slot[0])['name']} {FIELD_LABEL[slot[1]].lower()}"

    def scanned(self):
        return sum(1 for s in self.slots() if self.get(s) is not None)

    def total(self):
        return len(self.nodes) * len(FIELDS)

    def clash(self, slot, code):
        """Why `code` may not go into `slot` (None if it may). Every card can be used once:
        not on another node, and not twice within the same node."""
        for other in self.slots():
            if other == slot or self.get(other) != code:
                continue
            if other[0] != slot[0]:
                return f"This card is already used by {self.describe(other)}."
            return (f"This card is already this node's {FIELD_LABEL[other[1]].lower()}; the three "
                    f"codes of a node must be different cards.")
        return None

    def conflicts(self):
        """Every rule violation already in the map: [(slot_a, slot_b, code, why)]."""
        filled = [(s, self.get(s)) for s in self.slots() if self.get(s) is not None]
        out = []
        for i, (a, va) in enumerate(filled):
            for b, vb in filled[i + 1:]:
                if va != vb:
                    continue
                why = ("two different nodes use the same card" if a[0] != b[0]
                       else "two codes of one node are the same card")
                out.append((a, b, va, why))
        return out

    def conflict_slots(self):
        bad = set()
        for a, b, _code, _why in self.conflicts():
            bad.update((a, b))
        return bad

    def to_json(self):
        return {
            "format": "station-map",
            "version": 3,
            "mapName": self.name,
            "sourceLocationDetail": self.source,
            "savedAt": time.strftime("%Y-%m-%dT%H:%M:%S"),
            "nodes": [dict({"nodeId": n["id"], "nodeName": n["name"]},
                           **{JSON_KEY[f]: n[f] for f in FIELDS}) for n in self.nodes],
        }

    @classmethod
    def from_json(cls, data):
        if not isinstance(data, dict) or data.get("format") != "station-map" or data.get("version") != 3:
            raise MapFileError("This is not a saved station map file made by this version of the tool. "
                               "(To start a new one, use 'Open map file'.)")
        name = data.get("mapName")
        if not isinstance(name, str) or not name.strip():
            raise MapFileError("The station map has no mapName.")
        raw = data.get("nodes")
        if not isinstance(raw, list) or not raw:
            raise MapFileError("The station map has no nodes.")
        nodes, seen = [], set()
        for item in raw:
            if not isinstance(item, dict):
                raise MapFileError("A node entry is not an object.")
            nid = item.get("nodeId")
            if isinstance(nid, bool) or not isinstance(nid, int):
                raise MapFileError(f"nodeId {nid!r} is not an integer.")
            if nid in seen:
                raise MapFileError(f"nodeId {nid} appears twice.")
            seen.add(nid)
            node = {"id": nid, "name": str(item.get("nodeName") or f"Node {nid}")}
            for field in FIELDS:
                v = item.get(JSON_KEY[field])
                if v is not None and (isinstance(v, bool) or not isinstance(v, int)
                                      or not 0 <= v <= MAX_CODE):
                    raise MapFileError(f"Node {nid}: {JSON_KEY[field]} {v!r} is not a valid code.")
                node[field] = v
            nodes.append(node)
        return cls(name.strip(), str(data.get("sourceLocationDetail") or ""), nodes)


def parse_map_data(data):
    """Build an empty StationMap (no codes yet) from a map file's JSON."""
    if not isinstance(data, dict):
        raise MapFileError("A map file must be a JSON object.")
    try:
        header = data["Header"][0]
        location = str(header["location_Detail"])
    except (KeyError, IndexError, TypeError):
        raise MapFileError("This does not look like a map file: Header[0].location_Detail is missing.")
    name = base_map_name(location)
    if not name:
        raise MapFileError("location_Detail in the map file is empty.")
    raw = data.get("NodeDetails")
    if not isinstance(raw, list):
        raise MapFileError("This does not look like a map file: NodeDetails is missing.")
    nodes, seen = [], set()
    for item in raw:
        if not isinstance(item, dict) or "Node_ID" not in item:
            continue                            # the {"Num_of_Nodes": n} entry
        nid = item["Node_ID"]
        if isinstance(nid, bool) or not isinstance(nid, int):
            raise MapFileError(f"Node_ID {nid!r} is not an integer.")
        if nid in seen:
            raise MapFileError(f"Node_ID {nid} appears twice in the map file.")
        seen.add(nid)
        node = {"id": nid, "name": str(item.get("NodeName") or f"Node {nid}")}
        node.update({f: None for f in FIELDS})
        nodes.append(node)
    if not nodes:
        raise MapFileError("The map file contains no nodes.")
    smap = StationMap(name, location, nodes)
    declared = header.get("Num_of_Nodes")
    if isinstance(declared, int) and declared != len(nodes):
        smap.notes.append(f"The header says {declared} nodes but {len(nodes)} were found.")
    return smap


class Report:
    def __init__(self):
        self.errors = []
        self.warnings = []
        self.infos = []
        self.rows = []                          # preview rows, one per command that is updated
        self.updated = 0
        self.reverse_used = 0

    @property
    def ok(self):
        return not self.errors


def _wf_label(wf, index):
    name = wf.get("workflowName") if isinstance(wf, dict) else None
    return str(name) if name else f"#{index + 1}"


def build_workflow(data, smap):
    """Return (new_data or None, Report). new_data is None when anything blocks the export."""
    rep = Report()
    if smap is None:
        rep.errors.append("No station map is loaded.")
        return None, rep
    wfs = data.get("workflows") if isinstance(data, dict) else None
    if not isinstance(wfs, list) or not wfs:
        rep.errors.append("The workflow file contains no workflows.")
        return None, rep

    # 1. every workflow must use the same mapName, and it must be the station map's map
    names = {}
    for i, wf in enumerate(wfs):
        nm = wf.get("mapName") if isinstance(wf, dict) else None
        if not isinstance(nm, str) or not nm.strip():
            rep.errors.append(f"Workflow '{_wf_label(wf, i)}' has no mapName.")
            continue
        names.setdefault(nm.strip(), []).append(_wf_label(wf, i))
    if len(names) > 1:
        detail = "; ".join(f"'{n}' in {', '.join(ls)}" for n, ls in names.items())
        rep.errors.append(f"The workflows do not all use the same mapName: {detail}.")
    elif len(names) == 1:
        nm = next(iter(names))
        if nm != smap.name:
            rep.errors.append(f"The workflow map '{nm}' does not match the station map '{smap.name}'.")
        else:
            rep.infos.append(f"Map name '{nm}' matches in all {len(wfs)} workflow(s).")
    top = data.get("mapName")
    if isinstance(top, str) and names and top.strip() not in names:
        rep.warnings.append(f"The file's own mapName '{top}' differs from its workflows.")

    # 2. card rules: a broken station map must never be exported
    for a, b, code, why in smap.conflicts():
        rep.errors.append(f"Card {code}: {why} ({smap.describe(a)} and {smap.describe(b)}).")

    # 3. every command that carries station/stop codes gets the codes of its destination node
    new = copy.deepcopy(data)
    missing = {}                                # node_id -> [field, ...] still empty
    seen_commands = 0
    for wi, wf in enumerate(new["workflows"]):
        label = _wf_label(wf, wi)
        cmds = wf.get("commands") if isinstance(wf, dict) else None
        if not isinstance(cmds, list) or not cmds:
            rep.errors.append(f"Workflow '{label}' has no commands. Add its commands first.")
            continue
        for ci, cmd in enumerate(cmds, start=1):
            args = cmd.get("args") if isinstance(cmd, dict) else None
            if not isinstance(args, dict) or ("stationCode" not in args and "stopCode" not in args):
                continue                        # e.g. Lift: nothing to update
            seen_commands += 1
            where = f"Workflow '{label}', command #{ci} ({cmd.get('command', '?')})"
            dest = _as_int(args.get("destination"))
            if dest is None:
                rep.errors.append(f"{where}: has no valid destination.")
                continue
            node = smap.node(dest)
            if node is None:
                rep.errors.append(f"{where}: destination {dest} is not a node of the map.")
                continue
            direction = str(args.get("direction", "")).strip().lower()
            if direction in FORWARD_WORDS:
                st_key, sp_key, used = "station", "fwd_stop", "forward"
            elif direction in REVERSE_WORDS:
                st_key, sp_key, used = "station", "rev_stop", "reverse"
            else:
                rep.errors.append(f"{where}: direction {args.get('direction')!r} must be "
                                  f"'forward', 'reverse' or 'backward'.")
                continue
            empty = [k for k in (st_key, sp_key) if node[k] is None]
            if empty:
                lst = missing.setdefault(dest, [])
                lst.extend(k for k in empty if k not in lst)
                continue
            rep.rows.append({"workflow": label, "index": ci, "command": str(cmd.get("command", "")),
                             "dest": dest, "direction": direction, "used": used,
                             "old_station": args.get("stationCode"), "old_stop": args.get("stopCode"),
                             "new_station": node[st_key], "new_stop": node[sp_key]})
            args["stationCode"] = node[st_key]
            args["stopCode"] = node[sp_key]
            rep.updated += 1
            rep.reverse_used += used == "reverse"
    for nid, fields in missing.items():
        n = smap.node(nid)
        label = f"Node {nid}" if n["name"].strip().lower() == f"node {nid}" else f"Node {nid} ({n['name']})"
        what = " and ".join(FIELD_LABEL[f].lower() for f in FIELDS if f in fields)
        rep.errors.append(f"{label} is used by the workflow but has no {what}. "
                          f"Scan it in the Station Map tab.")
    if seen_commands == 0 and not any("has no commands" in e for e in rep.errors):
        rep.errors.append("No command with a destination and station/stop codes was found "
                          "in the workflow. Add the commands first.")

    for note in smap.notes:
        rep.warnings.append(note)
    if rep.errors:
        return None, rep
    rep.infos.append(f"{rep.updated} command(s) in {len(wfs)} workflow(s) will be updated "
                     f"({rep.updated - rep.reverse_used} forward, {rep.reverse_used} reverse).")
    return new, rep


# ====================================================================== READER THREAD
def _port_key(device):
    """Sort COM2 before COM10."""
    m = re.search(r"(\d+)$", device)
    return re.sub(r"\d+$", "", device), int(m.group(1)) if m else 0


class FrameReader(threading.Thread):
    """Owns reading from the open port; posts events to a queue.

    Events: ("tag", hex, low32, full40, t) | ("bad", text) | ("error", message)
    """

    def __init__(self, ser, events, framing="stx"):
        super().__init__(name="rfid-reader", daemon=True)
        self.ser = ser
        self.events = events
        self.framing = framing
        self._halt = threading.Event()          # not "_stop": Thread uses that name

    def stop(self):
        self._halt.set()

    def run(self):
        if self.framing == "plain12":
            self._run_plain12()
        else:
            self._run_stx()

    def _run_plain12(self):
        """EM-18: 12 ASCII chars (10 data + 2 XOR checksum), no start/end byte.
        Frames are told apart by the silence between them."""
        buf = bytearray()
        last_rx = 0.0
        try:
            while not self._halt.is_set():
                data = self.ser.read(max(1, self.ser.in_waiting))
                if not data:
                    continue
                now = time.monotonic()
                if buf and now - last_rx > EM18_GAP:
                    buf.clear()                 # stale partial frame
                last_rx = now
                buf.extend(data)
                while len(buf) >= EM18_FRAME:
                    text = bytes(buf[:EM18_FRAME]).decode("ascii", errors="replace")
                    del buf[:EM18_FRAME]
                    tag = parse_em18(text)
                    if tag:
                        self.events.put(("tag", *tag, time.time()))
                    else:
                        self.events.put(("bad", text.strip()))
                        buf.clear()
        except (serial.SerialException, OSError) as e:
            if not self._halt.is_set():
                self.events.put(("error", str(e)))

    def _run_stx(self):
        buf = bytearray()
        in_frame = False
        try:
            while not self._halt.is_set():
                data = self.ser.read(64)        # waits up to the port timeout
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


# ====================================================================== UI HELPERS
def init_fonts(root):
    global FONT, FONT_B, FONT_S, FONT_H, FONT_MONO, FONT_BIG
    fams = set(tkfont.families(root))
    base = next((f for f in ("Segoe UI", "Inter", "Ubuntu", "DejaVu Sans") if f in fams),
                tkfont.nametofont("TkDefaultFont").actual("family"))
    mono = next((f for f in ("Consolas", "DejaVu Sans Mono", "Courier New") if f in fams), "Courier")
    FONT, FONT_B, FONT_S = (base, 10), (base, 10, "bold"), (base, 9)
    FONT_H = (base, 16, "bold")
    FONT_MONO, FONT_BIG = (mono, 12, "bold"), (mono, 30, "bold")


def init_styles(root):
    st = ttk.Style(root)
    st.theme_use("clam")
    st.configure(".", font=FONT, background=BG, foreground=TEXT)
    st.configure("TNotebook", background=BG, borderwidth=0, tabmargins=(0, 0, 0, 0))
    st.configure("TNotebook.Tab", padding=(22, 10), font=FONT_B, background="#E6EAF4",
                 foreground=MUTED, borderwidth=0)
    st.map("TNotebook.Tab", background=[("selected", CARD)], foreground=[("selected", ACCENT)])
    st.configure("Treeview", background=CARD, fieldbackground=CARD, foreground=TEXT,
                 rowheight=30, borderwidth=0, font=FONT)
    st.configure("Treeview.Heading", background="#EEF1F8", foreground=MUTED, relief="flat",
                 font=FONT_B, padding=(8, 7))
    st.map("Treeview", background=[("selected", ACCENT_SOFT)], foreground=[("selected", TEXT)])
    st.map("Treeview.Heading", background=[("active", "#E3E8F3")])
    st.configure("TCombobox", fieldbackground=CARD, background=CARD, bordercolor=BORDER,
                 lightcolor=CARD, darkcolor=CARD, arrowcolor=MUTED, padding=6)
    st.map("TCombobox", fieldbackground=[("readonly", CARD)], bordercolor=[("focus", ACCENT)])
    st.configure("Card.TCheckbutton", background=CARD, foreground=TEXT, font=FONT)
    st.map("Card.TCheckbutton", background=[("active", CARD)])
    st.configure("Green.Horizontal.TProgressbar", troughcolor="#E5E8F0", background=GREEN,
                 bordercolor="#E5E8F0", lightcolor=GREEN, darkcolor=GREEN, thickness=8)
    st.configure("Vertical.TScrollbar", background="#D5DAE8", troughcolor=BG, bordercolor=BG,
                 arrowcolor=MUTED, relief="flat")
    root.option_add("*TCombobox*Listbox.font", FONT)


class Btn(tk.Label):
    """Flat coloured button that looks the same on every OS."""
    KINDS = {                                   # normal, text, hover
        "primary": (ACCENT, "#FFFFFF", ACCENT_DARK),
        "success": (GREEN, "#FFFFFF", GREEN_DARK),
        "danger": (RED, "#FFFFFF", RED_DARK),
        "warn": (AMBER, "#FFFFFF", AMBER_DARK),
        "ghost": ("#E8ECF6", TEXT, "#D8DEEE"),
    }

    def __init__(self, master, text, command=None, kind="ghost", font=None, padx=16, pady=8):
        super().__init__(master, text=text, font=font or FONT_B, padx=padx, pady=pady)
        self._kind, self._command = kind, command
        self._enabled, self._hover = True, False
        self.bind("<Enter>", lambda e: self._set_hover(True))
        self.bind("<Leave>", lambda e: self._set_hover(False))
        self.bind("<ButtonRelease-1>", self._release)
        self._paint()

    def _set_hover(self, on):
        self._hover = on
        self._paint()

    def _release(self, e):
        if (self._enabled and self._command and 0 <= e.x < self.winfo_width()
                and 0 <= e.y < self.winfo_height()):
            self._command()

    def _paint(self):
        bg, fg, hov = self.KINDS[self._kind]
        if self._enabled:
            self.configure(bg=hov if self._hover else bg, fg=fg, cursor="hand2")
        else:
            self.configure(bg=DIS_BG, fg=DIS_FG, cursor="arrow")

    def set(self, text=None, kind=None, enabled=None):
        if text is not None:
            self.configure(text=text)
        if kind is not None:
            self._kind = kind
        if enabled is not None:
            self._enabled = enabled
        self._paint()


class Pill(tk.Label):
    COLORS = {"ok": (GREEN_SOFT, GREEN_DARK), "warn": (AMBER_SOFT, AMBER_DARK),
              "err": (RED_SOFT, RED_DARK), "idle": ("#E8ECF6", MUTED), "info": (ACCENT_SOFT, ACCENT_DARK)}

    def __init__(self, master, text="", kind="idle", **kw):
        super().__init__(master, font=FONT_S, padx=10, pady=3, **kw)
        self.set(text, kind)

    def set(self, text, kind):
        bg, fg = self.COLORS[kind]
        self.configure(text=text, bg=bg, fg=fg)


def card(parent, title=None, grid=None):
    """White panel with a thin border; returns (outer, inner). Pack things into inner."""
    outer = tk.Frame(parent, bg=CARD, highlightthickness=1, highlightbackground=BORDER)
    if grid:
        outer.grid(**grid)
    inner = tk.Frame(outer, bg=CARD)
    inner.pack(fill="both", expand=True, padx=16, pady=14)
    if title:
        tk.Label(inner, text=title.upper(), font=FONT_S, fg=MUTED, bg=CARD).pack(anchor="w", pady=(0, 8))
    return outer, inner


def short_path(path, n=60):
    return path if len(path) <= n else "…" + path[-(n - 1):]


# ====================================================================== STATION MAP TAB
COL_W = {"node": 170, "station": 160, "fwd_stop": 160, "rev_stop": 160, "state": 110}
COLUMNS = ("node",) + FIELDS + ("state",)


class MapTab(tk.Frame):
    def __init__(self, parent, app):
        super().__init__(parent, bg=BG)
        self.app = app
        self.sel = None                         # (node_id, field)
        self.armed = False
        self.arm_time = 0.0
        self.msg = ""                           # red message under the Scan button
        self.advance = tk.BooleanVar(value=True)
        self.cells = {}                         # (node_id, field) -> (box, label)
        self.pills = {}                         # node_id -> Pill
        self._flash_jobs = {}
        self._build()
        self.rebuild_grid()

    # ----------------------------------------------------------- layout
    def _build(self):
        self.columnconfigure(0, weight=1)
        self.rowconfigure(1, weight=1)
        # --- source card
        _, src = card(self, grid=dict(row=0, column=0, columnspan=2, sticky="ew", pady=(0, 12)))
        row = tk.Frame(src, bg=CARD)
        row.pack(fill="x")
        Btn(row, "Open map file…", self.app.open_map_file, "primary").pack(side="left")
        Btn(row, "Open saved station map…", self.app.open_station_map).pack(side="left", padx=8)
        self.info_var = tk.StringVar()
        tk.Label(row, textvariable=self.info_var, font=FONT, bg=CARD, fg=TEXT, anchor="w",
                 justify="left").pack(side="left", padx=(16, 0), fill="x", expand=True)
        tk.Label(src, bg=CARD, fg=MUTED, font=FONT_S, justify="left", anchor="w", wraplength=1100,
                 text="3-tag solution: the Station code is the same for both directions. The "
                      "workflow's direction picks the stop code: “forward” gets the Forward stop; "
                      "“reverse” or “backward” gets the Reverse stop. Every card can be used once: "
                      "not on two nodes, and not twice within a node.").pack(fill="x", pady=(10, 0))

        # --- node grid card
        _, ginner = card(self, grid=dict(row=1, column=0, sticky="nsew", padx=(0, 12)))
        head = tk.Frame(ginner, bg=CARD)
        head.pack(fill="x")
        for c, key in enumerate(COLUMNS):
            text = "NODE" if key == "node" else ("STATE" if key == "state" else FIELD_HEAD[key])
            tk.Label(head, text=text, font=FONT_S, fg=MUTED, bg=CARD, anchor="w").grid(
                row=0, column=c, sticky="w", padx=8, pady=(0, 6))
            head.columnconfigure(c, minsize=COL_W[key])
        tk.Frame(ginner, bg=BORDER, height=1).pack(fill="x")
        wrap = tk.Frame(ginner, bg=CARD)
        wrap.pack(fill="both", expand=True)
        self.canvas = tk.Canvas(wrap, bg=CARD, highlightthickness=0, borderwidth=0)
        sb = ttk.Scrollbar(wrap, orient="vertical", command=self.canvas.yview)
        self.canvas.configure(yscrollcommand=sb.set)
        sb.pack(side="right", fill="y")
        self.canvas.pack(side="left", fill="both", expand=True)
        self.grid_frame = tk.Frame(self.canvas, bg=CARD)
        self._win = self.canvas.create_window((0, 0), window=self.grid_frame, anchor="nw")
        self.grid_frame.bind("<Configure>",
                             lambda e: self.canvas.configure(scrollregion=self.canvas.bbox("all")))
        self.canvas.bind("<Configure>", lambda e: self.canvas.itemconfigure(self._win, width=e.width))
        self.canvas.bind("<Enter>", lambda e: self._bind_wheel(True))
        self.canvas.bind("<Leave>", lambda e: self._bind_wheel(False))
        self.empty_lbl = tk.Label(ginner, bg=CARD, fg=MUTED, font=FONT, justify="center",
                                  text="No map loaded yet.\n\nOpen a map file (or a saved station map) "
                                       "to list its nodes here.")

        # --- scan panel
        souter, side = card(self, "Scan", grid=dict(row=1, column=1, sticky="ns"))
        souter.configure(width=310)
        souter.pack_propagate(False)            # keep the panel width; height follows the row
        tk.Label(side, text="Selected field", font=FONT_S, fg=MUTED, bg=CARD).pack(anchor="w")
        self.sel_var = tk.StringVar()
        tk.Label(side, textvariable=self.sel_var, font=(FONT_B[0], 12, "bold"), bg=CARD, fg=TEXT,
                 anchor="w", justify="left", wraplength=270).pack(anchor="w", pady=(2, 0), fill="x")
        self.cur_var = tk.StringVar()
        tk.Label(side, textvariable=self.cur_var, font=FONT_S, bg=CARD, fg=MUTED, anchor="w",
                 justify="left", wraplength=270).pack(anchor="w", pady=(0, 12), fill="x")
        self.scan_btn = Btn(side, "Scan", self.on_scan, "primary", font=(FONT_B[0], 12, "bold"), pady=12)
        self.scan_btn.pack(fill="x")
        self.hint_var = tk.StringVar()
        tk.Label(side, textvariable=self.hint_var, font=FONT_S, bg=CARD, fg=MUTED, wraplength=270,
                 justify="left", anchor="w").pack(anchor="w", pady=(8, 0), fill="x")
        self.msg_var = tk.StringVar()
        tk.Label(side, textvariable=self.msg_var, font=FONT_B, bg=CARD, fg=RED_DARK, wraplength=270,
                 justify="left", anchor="w").pack(anchor="w", pady=(6, 4), fill="x")
        self.clear_btn = Btn(side, "Clear this field", self.clear_field, "ghost")
        self.clear_btn.pack(fill="x", pady=(6, 0))
        ttk.Checkbutton(side, text="Select the next field after a scan", variable=self.advance,
                        style="Card.TCheckbutton").pack(anchor="w", pady=(12, 0))
        tk.Label(side, text="Tip: double-click a field to type a code by hand.", font=FONT_S,
                 bg=CARD, fg=MUTED, wraplength=270, justify="left").pack(anchor="w", pady=(4, 0))
        tk.Frame(side, bg=BORDER, height=1).pack(fill="x", pady=14)
        self.prog_var = tk.StringVar()
        tk.Label(side, textvariable=self.prog_var, font=FONT_B, bg=CARD, fg=TEXT).pack(anchor="w")
        self.prog = ttk.Progressbar(side, style="Green.Horizontal.TProgressbar", maximum=1, value=0)
        self.prog.pack(fill="x", pady=(6, 4))
        self.dup_var = tk.StringVar()
        tk.Label(side, textvariable=self.dup_var, font=FONT_S, bg=CARD, fg=RED_DARK, wraplength=270,
                 justify="left", anchor="w").pack(anchor="w", fill="x")
        bottom = tk.Frame(side, bg=CARD)
        bottom.pack(side="bottom", fill="x")
        self.dirty_pill = Pill(bottom, "", "idle")
        self.dirty_pill.pack(anchor="w", pady=(0, 8))
        brow = tk.Frame(bottom, bg=CARD)
        brow.pack(fill="x")
        self.save_btn = Btn(brow, "Save", lambda: self.app.save_station_map(False), "success")
        self.save_btn.pack(side="left", fill="x", expand=True)
        self.saveas_btn = Btn(brow, "Save as…", lambda: self.app.save_station_map(True), "ghost")
        self.saveas_btn.pack(side="left", fill="x", expand=True, padx=(8, 0))

    def _bind_wheel(self, on):
        if on:
            self.canvas.bind_all("<MouseWheel>", self._wheel)
            self.canvas.bind_all("<Button-4>", self._wheel)
            self.canvas.bind_all("<Button-5>", self._wheel)
        else:
            for ev in ("<MouseWheel>", "<Button-4>", "<Button-5>"):
                self.canvas.unbind_all(ev)

    def _wheel(self, e):
        step = -1 if (e.num == 4 or getattr(e, "delta", 0) > 0) else 1
        if self.grid_frame.winfo_height() > self.canvas.winfo_height():
            self.canvas.yview_scroll(step * 2, "units")

    # ----------------------------------------------------------- grid
    def rebuild_grid(self):
        """Redraw the node rows. Called when a different map is loaded."""
        for w in self.grid_frame.winfo_children():
            w.destroy()
        self.cells.clear()
        self.pills.clear()
        self.sel, self.armed, self.msg = None, False, ""
        smap = self.app.smap
        if smap is None:
            self.empty_lbl.place(relx=0.5, rely=0.5, anchor="center")
        else:
            self.empty_lbl.place_forget()
        for c, key in enumerate(COLUMNS):
            self.grid_frame.columnconfigure(c, minsize=COL_W[key])
        for r, n in enumerate(smap.nodes if smap else []):
            nf = tk.Frame(self.grid_frame, bg=CARD)
            nf.grid(row=r, column=0, sticky="w", padx=8, pady=6)
            tk.Label(nf, text=n["name"], font=FONT_B, bg=CARD, fg=TEXT, anchor="w").pack(anchor="w")
            tk.Label(nf, text=f"Node ID {n['id']}", font=FONT_S, bg=CARD, fg=MUTED, anchor="w").pack(anchor="w")
            for c, field in enumerate(FIELDS, start=1):
                box = tk.Frame(self.grid_frame, bg=CELL, highlightthickness=2, highlightbackground=CELL,
                               cursor="hand2")
                lab = tk.Label(box, bg=CELL, font=FONT_MONO, width=11, pady=9)
                lab.pack(fill="both", expand=True)
                key = (n["id"], field)
                for w in (box, lab):
                    w.bind("<Button-1>", lambda e, k=key: self.select(k))
                    w.bind("<Double-Button-1>", lambda e, k=key: self.edit_value(k))
                box.grid(row=r, column=c, sticky="ew", padx=8, pady=6)
                self.cells[key] = (box, lab)
            pill = Pill(self.grid_frame)
            pill.grid(row=r, column=len(FIELDS) + 1, sticky="w", padx=8)
            self.pills[n["id"]] = pill
        self.refresh()

    def refresh(self):
        """Repaint values, colours, side panel. Cheap; call after any change."""
        smap = self.app.smap
        bad = smap.conflict_slots() if smap else set()
        for key, (box, lab) in self.cells.items():
            v = smap.get(key)
            selected = key == self.sel
            if self.armed and selected:
                bg, fg, border, text = AMBER_SOFT, AMBER_DARK, AMBER, "waiting…"
            else:
                text = str(v) if v is not None else "—"
                if key in bad:
                    bg, fg = RED_SOFT, RED_DARK
                elif v is not None:
                    bg, fg = GREEN_SOFT, GREEN_DARK
                else:
                    bg, fg = CELL, MUTED
                border = ACCENT if selected else bg
            box.configure(bg=bg, highlightbackground=border)
            lab.configure(bg=bg, fg=fg, text=text)
        if smap:
            for n in smap.nodes:
                have = sum(n[f] is not None for f in FIELDS)
                if any((n["id"], f) in bad for f in FIELDS):
                    self.pills[n["id"]].set("Conflict", "err")
                elif have == len(FIELDS):
                    self.pills[n["id"]].set("Complete", "ok")
                elif have == 0:
                    self.pills[n["id"]].set("Empty", "idle")
                else:
                    self.pills[n["id"]].set(f"{have} of {len(FIELDS)}", "warn")
        self._refresh_source()
        self.update_scan_panel()

    def _refresh_source(self):
        smap = self.app.smap
        if smap is None:
            self.info_var.set("No map loaded. Open a map file, or a saved station map.")
        else:
            src = f"   (from “{smap.source}”)" if smap.source and smap.source != smap.name else ""
            where = f"\n{short_path(self.app.map_path)}" if self.app.map_path else "\nnot saved yet"
            self.info_var.set(f"{smap.name}{src}  ·  {len(smap.nodes)} nodes{where}")

    def update_scan_panel(self):
        smap = self.app.smap
        if self.sel and smap:
            node = smap.node(self.sel[0])
            self.sel_var.set(f"{node['name']} · {FIELD_LABEL[self.sel[1]]}")
            v = node[self.sel[1]]
            self.cur_var.set(f"Current code: {v}" if v is not None else "Current code: empty")
        else:
            self.sel_var.set("None selected")
            self.cur_var.set("Click a box in the table")
        connected = self.app.connected
        has_value = bool(self.sel and smap and smap.get(self.sel) is not None)
        if self.armed:
            self.scan_btn.set("Waiting for card…", "warn", True)
            self.hint_var.set("Hold a card over the reader now. Click the button again to cancel.")
        elif not self.sel:
            self.scan_btn.set("Scan", "primary", False)
            self.hint_var.set("Select a field first.")
        elif not connected:
            self.scan_btn.set("Scan", "primary", False)
            self.hint_var.set("Connect the reader (top of the window) to enable scanning.")
        else:
            self.scan_btn.set("Scan again" if has_value else "Scan", "primary", True)
            self.hint_var.set("Press Scan, then present the card.")
        self.msg_var.set(self.msg)
        self.clear_btn.set(enabled=has_value)
        total = smap.total() if smap else 0
        done = smap.scanned() if smap else 0
        self.prog.configure(maximum=max(total, 1), value=done)
        self.prog_var.set(f"{done} of {total} codes scanned")
        n_bad = len(smap.conflicts()) if smap else 0
        self.dup_var.set(f"⚠ {n_bad} card conflict(s) in this map (red boxes). Export is blocked "
                         f"until they are fixed." if n_bad else "")
        self.dirty_pill.set("● Unsaved changes" if self.app.dirty else
                            ("Saved" if self.app.map_path else ""), "warn" if self.app.dirty else "ok")
        can_save = smap is not None
        self.save_btn.set(enabled=can_save and (self.app.dirty or not self.app.map_path))
        self.saveas_btn.set(enabled=can_save)

    # ----------------------------------------------------------- actions
    def select(self, key):
        self.armed, self.msg = False, ""
        self.sel = key
        self.refresh()

    def on_scan(self):
        self.msg = ""
        if self.armed:
            self.armed = False
        elif self.sel and self.app.connected:
            self.armed = True
            self.arm_time = time.time()
        self.refresh()

    def clear_field(self):
        if self.sel and self.app.smap:
            self.armed, self.msg = False, ""
            self.app.smap.node(self.sel[0])[self.sel[1]] = None
            self.app.mark_dirty()
            self.refresh()

    def edit_value(self, key):
        self.select(key)
        smap = self.app.smap
        v = simpledialog.askinteger(
            "Type a code", f"{smap.describe(key)}\n\nCode (decimal, 0 - {MAX_CODE}):",
            parent=self, initialvalue=smap.get(key), minvalue=0, maxvalue=MAX_CODE)
        if v is None:
            return
        why = smap.clash(key, v)
        if why:
            messagebox.showwarning("Card not allowed", f"{v}\n\n{why}", parent=self)
            return
        smap.node(key[0])[key[1]] = v
        self.app.mark_dirty()
        self.refresh()

    def handle_tag(self, low32, t):
        """Called by the app for every card the reader sees."""
        if not (self.armed and self.sel and self.app.smap and t >= self.arm_time):
            return
        key = self.sel
        why = self.app.smap.clash(key, low32)
        if why:                                 # rule broken: keep waiting for another card
            self.msg = f"{low32} rejected. {why} Present a different card."
            self.refresh()
            self._flash(key, RED, "#FFFFFF")
            return
        self.app.smap.node(key[0])[key[1]] = low32
        self.armed, self.msg = False, ""
        self.app.mark_dirty()
        if self.advance.get():
            slots = self.app.smap.slots()
            i = slots.index(key)
            if i + 1 < len(slots):
                self.sel = slots[i + 1]
        self.refresh()
        self._flash(key, GREEN, "#FFFFFF")

    def _flash(self, key, bg, fg):
        box, lab = self.cells[key]
        box.configure(highlightbackground=bg, bg=bg)
        lab.configure(bg=bg, fg=fg)
        if key in self._flash_jobs:
            self.after_cancel(self._flash_jobs[key])
        self._flash_jobs[key] = self.after(450, self.refresh)


# ====================================================================== WORKFLOW GENERATOR TAB
class GenTab(tk.Frame):
    def __init__(self, parent, app):
        super().__init__(parent, bg=BG)
        self.app = app
        self.report = None
        self.new_data = None
        self.columnconfigure(0, weight=1)
        self.rowconfigure(2, weight=1)

        # step 1 - station map
        _, c1 = card(self, grid=dict(row=0, column=0, sticky="ew", pady=(0, 12)))
        r1 = tk.Frame(c1, bg=CARD)
        r1.pack(fill="x")
        tk.Label(r1, text="1", font=FONT_B, bg=ACCENT, fg="#FFFFFF", width=3).pack(side="left")
        tk.Label(r1, text="Station map", font=FONT_B, bg=CARD, fg=TEXT).pack(side="left", padx=(10, 16))
        self.map_var = tk.StringVar()
        tk.Label(r1, textvariable=self.map_var, font=FONT, bg=CARD, fg=TEXT, anchor="w",
                 justify="left").pack(side="left", fill="x", expand=True)
        self.map_pill = Pill(r1)
        self.map_pill.pack(side="right", padx=(8, 0))
        Btn(r1, "Load saved station map…", self.app.open_station_map).pack(side="right", padx=8)

        # step 2 - workflow
        _, c2 = card(self, grid=dict(row=1, column=0, sticky="ew", pady=(0, 12)))
        r2 = tk.Frame(c2, bg=CARD)
        r2.pack(fill="x")
        tk.Label(r2, text="2", font=FONT_B, bg=ACCENT, fg="#FFFFFF", width=3).pack(side="left")
        tk.Label(r2, text="Workflow file", font=FONT_B, bg=CARD, fg=TEXT).pack(side="left", padx=(10, 16))
        self.wf_var = tk.StringVar()
        tk.Label(r2, textvariable=self.wf_var, font=FONT, bg=CARD, fg=TEXT, anchor="w",
                 justify="left").pack(side="left", fill="x", expand=True)
        Btn(r2, "Open workflow file…", self.app.open_workflow, "primary").pack(side="right")

        # step 3 - checks + preview
        _, c3 = card(self, grid=dict(row=2, column=0, sticky="nsew"))
        tk.Label(c3, text="3   CHECKS AND PREVIEW", font=FONT_S, fg=MUTED, bg=CARD).pack(anchor="w", pady=(0, 6))
        self.checks = tk.Text(c3, height=6, font=FONT, bg="#FAFBFE", fg=TEXT, relief="flat", wrap="word",
                              highlightthickness=1, highlightbackground=BORDER, padx=10, pady=8,
                              cursor="arrow", state="disabled")
        self.checks.pack(fill="x")
        self.checks.tag_configure("err", foreground=RED_DARK)
        self.checks.tag_configure("warn", foreground=AMBER_DARK)
        self.checks.tag_configure("ok", foreground=GREEN_DARK)
        self.checks.tag_configure("muted", foreground=MUTED)
        cols = ("wf", "idx", "cmd", "dest", "dir", "station", "stop", "note")
        tw = tk.Frame(c3, bg=CARD)
        tw.pack(fill="both", expand=True, pady=(10, 0))
        self.tree = ttk.Treeview(tw, columns=cols, show="headings", selectmode="browse")
        for key, text, w, anchor in (("wf", "Workflow", 150, "w"), ("idx", "#", 40, "center"),
                                     ("cmd", "Command", 150, "w"), ("dest", "Dest", 55, "center"),
                                     ("dir", "Direction", 80, "center"),
                                     ("station", "Station code   old → new", 230, "w"),
                                     ("stop", "Stop code   old → new", 230, "w"),
                                     ("note", "Stop used", 110, "w")):
            self.tree.heading(key, text=text, anchor="w" if anchor == "w" else "center")
            self.tree.column(key, width=w, anchor=anchor, stretch=key in ("station", "stop"))
        self.tree.tag_configure("rev", background=ACCENT_SOFT)
        sb = ttk.Scrollbar(tw, orient="vertical", command=self.tree.yview)
        self.tree.configure(yscrollcommand=sb.set)
        sb.pack(side="right", fill="y")
        self.tree.pack(side="left", fill="both", expand=True)

        # bottom bar
        bar = tk.Frame(self, bg=BG)
        bar.grid(row=3, column=0, sticky="ew", pady=(12, 0))
        self.status_var = tk.StringVar()
        self.status_lbl = tk.Label(bar, textvariable=self.status_var, font=FONT_B, bg=BG, fg=MUTED,
                                   anchor="w", justify="left")
        self.status_lbl.pack(side="left", fill="x", expand=True)
        self.gen_btn = Btn(bar, "Generate workflow…", self.generate, "success", font=(FONT_B[0], 11, "bold"),
                           padx=22, pady=11)
        self.gen_btn.pack(side="right")
        self.refresh()

    def _say(self, kind, text):
        glyph = {"err": "✖  ", "warn": "⚠  ", "ok": "✔  ", "muted": ""}[kind]
        self.checks.insert("end", glyph + text + "\n", kind)

    def refresh(self):
        """Re-run all checks. Called after loading either file and when this tab is shown."""
        app = self.app
        smap = app.smap
        # step 1 / 2 labels
        if smap is None:
            self.map_var.set("None loaded - open one in the Station Map tab or load a saved one.")
            self.map_pill.set("missing", "err")
        else:
            self.map_var.set(f"{smap.name}  ·  {len(smap.nodes)} nodes")
            done, total = smap.scanned(), smap.total()
            self.map_pill.set(f"{done}/{total} codes", "ok" if done == total else "info")
        if app.wf_data is None:
            self.wf_var.set("None loaded.")
        else:
            wfs = app.wf_data.get("workflows") if isinstance(app.wf_data, dict) else None
            n = len(wfs) if isinstance(wfs, list) else 0
            self.wf_var.set(f"{os.path.basename(app.wf_path)}  ·  {n} workflow(s)")

        self.tree.delete(*self.tree.get_children())
        self.checks.configure(state="normal")
        self.checks.delete("1.0", "end")
        self.report, self.new_data = None, None
        if smap is None or app.wf_data is None:
            self._say("muted", "Load a station map and a workflow file to run the checks.")
            self.status_var.set("Waiting for both files.")
            self.status_lbl.configure(fg=MUTED)
            self.gen_btn.set(enabled=False)
            self.checks.configure(state="disabled")
            return
        new, rep = build_workflow(app.wf_data, smap)
        self.report, self.new_data = rep, new
        for m in rep.errors:
            self._say("err", m)
        for m in rep.warnings:
            self._say("warn", m)
        for m in rep.infos:
            self._say("ok", m)
        self.checks.configure(state="disabled")
        for r in rep.rows:
            self.tree.insert("", "end", tags=("rev",) if r["used"] == "reverse" else (), values=(
                r["workflow"], r["index"], r["command"], r["dest"], r["direction"],
                f"{r['old_station']}  →  {r['new_station']}", f"{r['old_stop']}  →  {r['new_stop']}",
                "Reverse stop" if r["used"] == "reverse" else "Forward stop"))
        if rep.ok:
            warn = f"  ({len(rep.warnings)} warning(s))" if rep.warnings else ""
            self.status_var.set(f"Ready: {rep.updated} command(s) will be updated.{warn}")
            self.status_lbl.configure(fg=GREEN_DARK)
            self.gen_btn.set(enabled=True)
        else:
            self.status_var.set(f"Blocked: {len(rep.errors)} problem(s) to fix first.")
            self.status_lbl.configure(fg=RED_DARK)
            self.gen_btn.set(enabled=False)

    def generate(self):
        app = self.app
        self.refresh()                          # never export from stale checks
        if self.new_data is None:
            return
        base, ext = os.path.splitext(os.path.basename(app.wf_path))
        path = filedialog.asksaveasfilename(
            parent=self, title="Save the updated workflow as", defaultextension=ext or ".json",
            initialdir=app.last_dir, initialfile=f"{base}_updated{ext or '.json'}",
            filetypes=[("JSON files", "*.json"), ("All files", "*.*")])
        if not path:
            return
        if os.path.abspath(path) == os.path.abspath(app.wf_path) and not messagebox.askyesno(
                "Overwrite the original?", "This is the file you opened. Overwrite it with the "
                "updated workflow?", parent=self):
            return
        try:
            write_json_atomic(path, self.new_data)
        except OSError as e:
            messagebox.showerror("Could not save", f"{path}\n\n{e}", parent=self)
            return
        app.last_dir = os.path.dirname(path)
        self.status_var.set(f"Saved: {path}")
        messagebox.showinfo("Workflow saved", f"Updated {self.report.updated} command(s).\n\n{path}",
                            parent=self)


# ====================================================================== TAG READER TAB
class ReaderTab(tk.Frame):
    def __init__(self, parent, app):
        super().__init__(parent, bg=BG)
        self.app = app
        self.count = self.bad = 0
        self.last_value = None
        self.columnconfigure(0, weight=1)
        self.rowconfigure(1, weight=1)
        _, big = card(self, grid=dict(row=0, column=0, sticky="ew", pady=(0, 12)))
        tk.Label(big, text="LAST CARD  (low 32 bits, decimal)", font=FONT_S, fg=MUTED, bg=CARD).pack(anchor="w")
        self.value_var = tk.StringVar(value="--------")
        self.value_lbl = tk.Label(big, textvariable=self.value_var, font=FONT_BIG, bg=CARD, fg=ACCENT)
        self.value_lbl.pack(anchor="w", pady=(4, 2))
        self.detail_var = tk.StringVar(value="Hex  —      Full 40-bit  —      Time  —")
        tk.Label(big, textvariable=self.detail_var, font=FONT_S, bg=CARD, fg=MUTED).pack(anchor="w")
        row = tk.Frame(big, bg=CARD)
        row.pack(fill="x", pady=(12, 0))
        Btn(row, "Copy value", self.copy_value, "primary").pack(side="left")
        Btn(row, "Clear history", self.clear).pack(side="left", padx=8)
        self.count_var = tk.StringVar(value="Cards read: 0")
        tk.Label(row, textvariable=self.count_var, font=FONT, bg=CARD, fg=MUTED).pack(side="right")
        _, hist = card(self, grid=dict(row=1, column=0, sticky="nsew"))
        tk.Label(hist, text="HISTORY", font=FONT_S, fg=MUTED, bg=CARD).pack(anchor="w", pady=(0, 6))
        tw = tk.Frame(hist, bg=CARD)
        tw.pack(fill="both", expand=True)
        self.tree = ttk.Treeview(tw, columns=("n", "time", "hex", "dec"), show="headings")
        for key, text, w in (("n", "#", 60), ("time", "Time", 110), ("hex", "Hex", 180),
                             ("dec", "Decimal (low 32)", 220)):
            self.tree.heading(key, text=text, anchor="w")
            self.tree.column(key, width=w, anchor="w")
        sb = ttk.Scrollbar(tw, orient="vertical", command=self.tree.yview)
        self.tree.configure(yscrollcommand=sb.set)
        sb.pack(side="right", fill="y")
        self.tree.pack(side="left", fill="both", expand=True)
        self._flash_job = None

    def add(self, hex_id, low32, full40, t):
        self.count += 1
        self.last_value = low32
        stamp = time.strftime("%H:%M:%S", time.localtime(t))
        self.value_var.set(str(low32))
        self.detail_var.set(f"Hex  {hex_id}      Full 40-bit  {full40}      Time  {stamp}")
        self.count_var.set(f"Cards read: {self.count}" + (f"   ({self.bad} malformed)" if self.bad else ""))
        self.tree.insert("", 0, values=(self.count, stamp, hex_id, low32))
        rows = self.tree.get_children()
        if len(rows) > HISTORY_MAX:
            self.tree.delete(*rows[HISTORY_MAX:])
        if self._flash_job:
            self.after_cancel(self._flash_job)
        self.value_lbl.configure(fg=GREEN)
        self._flash_job = self.after(500, lambda: self.value_lbl.configure(fg=ACCENT))

    def add_bad(self):
        self.bad += 1
        self.count_var.set(f"Cards read: {self.count}   ({self.bad} malformed)")

    def copy_value(self):
        if self.last_value is not None:
            self.clipboard_clear()
            self.clipboard_append(str(self.last_value))

    def clear(self):
        self.count = self.bad = 0
        self.last_value = None
        self.value_var.set("--------")
        self.detail_var.set("Hex  —      Full 40-bit  —      Time  —")
        self.count_var.set("Cards read: 0")
        self.tree.delete(*self.tree.get_children())


# ====================================================================== APP
class App:
    def __init__(self, root):
        self.root = root
        init_fonts(root)
        init_styles(root)
        root.title("Station Workflow Tool")
        root.configure(bg=BG)
        root.geometry("1300x820")
        root.minsize(1180, 740)

        # reader
        self.ser = None
        self.reader = None
        self.device = None
        self.model = DEFAULT_DEVICE
        self.events = queue.Queue()
        self._port_items = []
        self._note = ""
        self._flash_job = None
        # data
        self.smap = None                        # the station-map buffer
        self.map_path = None                    # where it was last saved / loaded from
        self.dirty = False
        self.wf_data = None
        self.wf_path = None
        self.last_dir = os.path.expanduser("~")

        self._build_header()
        self._build_reader_strip()
        self.nb = ttk.Notebook(root)
        self.nb.pack(fill="both", expand=True, padx=20, pady=(0, 20))
        self.map_tab = MapTab(self.nb, self)
        self.gen_tab = GenTab(self.nb, self)
        self.reader_tab = ReaderTab(self.nb, self)
        for tab, text in ((self.map_tab, "  Station Map  "), (self.gen_tab, "  Workflow Generator  "),
                          (self.reader_tab, "  Tag Reader  ")):
            self.nb.add(tab, text=text, padding=14)
        self.nb.bind("<<NotebookTabChanged>>", self._tab_changed)
        self.update_conn_ui()
        self.refresh_ports()
        self.poll_events()
        root.protocol("WM_DELETE_WINDOW", self.on_close)

    # ----------------------------------------------------------- header
    def _build_header(self):
        head = tk.Frame(self.root, bg=CARD)
        head.pack(fill="x")
        row = tk.Frame(head, bg=CARD)
        row.pack(fill="x", padx=20, pady=10)
        try:
            self.logo = tk.PhotoImage(data=LOGO_PNG_B64)
            tk.Label(row, image=self.logo, bg=CARD).pack(side="left")
        except tk.TclError:
            self.logo = None
        titles = tk.Frame(row, bg=CARD)
        titles.pack(side="left", padx=16)
        tk.Label(titles, text="Station Workflow Tool", font=FONT_H, bg=CARD, fg=TEXT).pack(anchor="w")
        tk.Label(titles, text="Scan the station cards once, then update any workflow file with them.",
                 font=FONT, bg=CARD, fg=MUTED).pack(anchor="w")
        tk.Frame(self.root, bg=ACCENT, height=3).pack(fill="x")

    def _build_reader_strip(self):
        strip = tk.Frame(self.root, bg=BG)
        strip.pack(fill="x", padx=20, pady=14)
        outer = tk.Frame(strip, bg=CARD, highlightthickness=1, highlightbackground=BORDER)
        outer.pack(fill="x")
        row = tk.Frame(outer, bg=CARD)
        row.pack(fill="x", padx=16, pady=10)
        tk.Label(row, text="READER", font=FONT_S, fg=MUTED, bg=CARD).pack(side="left", padx=(0, 10))
        self.device_var = tk.StringVar(value=DEFAULT_DEVICE)
        self.device_box = ttk.Combobox(row, textvariable=self.device_var, state="readonly", width=14,
                                       values=list(DEVICES))
        self.device_box.pack(side="left", padx=(0, 8))
        self.device_box.bind("<<ComboboxSelected>>", lambda e: self.update_conn_ui())
        self.port_var = tk.StringVar()
        self.port_box = ttk.Combobox(row, textvariable=self.port_var, state="readonly", width=34,
                                     postcommand=self.refresh_ports_now)
        self.port_box.pack(side="left")
        self.port_box.bind("<<ComboboxSelected>>", lambda e: self.update_conn_ui())
        self.conn_btn = Btn(row, "Connect", self.toggle_connection, "primary")
        self.conn_btn.pack(side="left", padx=10)
        self.conn_pill = Pill(row)
        self.conn_pill.pack(side="left", padx=4)
        # last card, visible from every tab
        self.last_lbl = tk.Label(row, text="--------", font=(FONT_MONO[0], 16, "bold"), bg=CARD, fg=ACCENT)
        self.last_lbl.pack(side="right")
        tk.Label(row, text="LAST CARD", font=FONT_S, fg=MUTED, bg=CARD).pack(side="right", padx=(0, 10))

    def _tab_changed(self, _e=None):
        if self.nb.select() == str(self.gen_tab):
            self.gen_tab.refresh()

    # ----------------------------------------------------------- ports / connection
    @property
    def connected(self):
        return self.ser is not None

    def selected_device(self):
        label = self.port_var.get()
        for dev, lab in self._port_items:
            if lab == label:
                return dev
        return None

    def refresh_ports_now(self):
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
                self.update_conn_ui()

    def refresh_ports(self):
        """Like the Arduino IDE: only ports that exist right now are listed."""
        self.refresh_ports_now()
        self.root.after(PORT_SCAN_MS, self.refresh_ports)

    def update_conn_ui(self):
        if self.connected:
            self.conn_btn.set("Disconnect", "danger", True)
            self.port_box.configure(state="disabled")
            self.device_box.configure(state="disabled")
            self.conn_pill.set(f"● Connected  {self.model}  {self.device}  {DEVICES[self.model]['baud']} baud", "ok")
        else:
            self.conn_btn.set("Connect", "primary", bool(self.selected_device()))
            self.port_box.configure(state="readonly")
            self.device_box.configure(state="readonly")
            if self._note:
                self.conn_pill.set(self._note, "err")
            elif self._port_items:
                self.conn_pill.set("Not connected", "idle")
            else:
                self.conn_pill.set("No serial port found", "warn")
        if hasattr(self, "map_tab"):
            self.map_tab.update_scan_panel()

    def toggle_connection(self):
        if self.connected:
            self.disconnect()
        else:
            self.connect()

    def connect(self):
        dev = self.selected_device()
        if not dev:
            return
        self._note = ""
        model = self.device_var.get()
        spec = DEVICES.get(model, DEVICES[DEFAULT_DEVICE])
        try:
            ser = serial.Serial(dev, spec["baud"], bytesize=serial.EIGHTBITS, parity=serial.PARITY_NONE,
                                stopbits=serial.STOPBITS_ONE, timeout=0.2)
            ser.reset_input_buffer()
        except (serial.SerialException, OSError, ValueError) as e:
            hint = ""
            if isinstance(e, PermissionError) or any(w in str(e).lower() for w in ("denied", "busy", "in use")):
                hint = ("\n\nThe port is probably in use by another program (Arduino IDE, PuTTY, "
                        "another copy of this app). Close it and try again.")
            messagebox.showerror("Cannot open port", f"{dev}: {e}{hint}")
            self._note = f"Could not open {dev}"
            self.update_conn_ui()
            return
        self.ser, self.device, self.model = ser, dev, model
        self.events = queue.Queue()
        self.reader = FrameReader(ser, self.events, spec["framing"])
        self.reader.start()
        self.update_conn_ui()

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
        self.map_tab.armed = False              # a pending scan can never complete now
        self.update_conn_ui()
        self.map_tab.refresh()

    def poll_events(self):
        try:
            while True:
                ev = self.events.get_nowait()
                if ev[0] == "tag":
                    self.on_tag(*ev[1:])
                elif ev[0] == "bad":
                    self.reader_tab.add_bad()
                elif ev[0] == "error":
                    self.disconnect(f"Connection lost: {ev[1]}"[:60])
                    break
        except queue.Empty:
            pass
        self.root.after(POLL_MS, self.poll_events)

    def on_tag(self, hex_id, low32, full40, t):
        self.reader_tab.add(hex_id, low32, full40, t)
        self.last_lbl.configure(text=str(low32), fg=GREEN)
        if self._flash_job:
            self.root.after_cancel(self._flash_job)
        self._flash_job = self.root.after(500, lambda: self.last_lbl.configure(fg=ACCENT))
        self.map_tab.handle_tag(low32, t)

    # ----------------------------------------------------------- files
    def mark_dirty(self):
        self.dirty = True
        self._title()

    def _title(self):
        name = f"{self.smap.name} - " if self.smap else ""
        self.root.title(f"{'* ' if self.dirty else ''}{name}Station Workflow Tool")

    def confirm_discard(self):
        """True if it is fine to replace the current buffer."""
        if not (self.smap and self.dirty):
            return True
        ans = messagebox.askyesnocancel("Unsaved changes", "The station map has unsaved changes.\n\n"
                                        "Save them first?", parent=self.root)
        if ans is None:
            return False
        if ans:
            return self.save_station_map(False)
        return True

    def _use_map(self, smap, path):
        self.smap, self.map_path, self.dirty = smap, path, False
        self._title()
        self.map_tab.rebuild_grid()
        self.gen_tab.refresh()

    def open_map_file(self):
        path = filedialog.askopenfilename(parent=self.root, title="Open the map file", initialdir=self.last_dir,
                                          filetypes=[("JSON files", "*.json"), ("All files", "*.*")])
        if path:
            self.load_map_path(path)

    def load_map_path(self, path):
        if not self.confirm_discard():
            return
        try:
            smap = parse_map_data(load_json_file(path))
        except MapFileError as e:
            messagebox.showerror("Cannot use this map file", f"{os.path.basename(path)}\n\n{e}", parent=self.root)
            return
        self.last_dir = os.path.dirname(path)
        self._use_map(smap, None)               # not marked dirty until a code is scanned

    def open_station_map(self):
        path = filedialog.askopenfilename(parent=self.root, title="Open a saved station map",
                                          initialdir=self.last_dir,
                                          filetypes=[("JSON files", "*.json"), ("All files", "*.*")])
        if path:
            self.load_station_map_path(path)

    def load_station_map_path(self, path):
        if not self.confirm_discard():
            return
        try:
            smap = StationMap.from_json(load_json_file(path))
        except MapFileError as e:
            messagebox.showerror("Cannot use this station map", f"{os.path.basename(path)}\n\n{e}",
                                 parent=self.root)
            return
        self.last_dir = os.path.dirname(path)
        self._use_map(smap, path)

    def save_station_map(self, save_as):
        """Returns True if the map was saved."""
        if self.smap is None:
            return False
        path = self.map_path
        if save_as or not path:
            path = filedialog.asksaveasfilename(
                parent=self.root, title="Save the station map as", defaultextension=".json",
                initialdir=self.last_dir, initialfile=f"{self.smap.name}_stations.json",
                filetypes=[("JSON files", "*.json"), ("All files", "*.*")])
            if not path:
                return False
        try:
            write_json_atomic(path, self.smap.to_json())
        except OSError as e:
            messagebox.showerror("Could not save", f"{path}\n\n{e}", parent=self.root)
            return False
        self.map_path, self.dirty = path, False
        self.last_dir = os.path.dirname(path)
        self._title()
        self.map_tab.refresh()
        return True

    def open_workflow(self):
        path = filedialog.askopenfilename(parent=self.root, title="Open the workflow file",
                                          initialdir=self.last_dir,
                                          filetypes=[("JSON files", "*.json"), ("All files", "*.*")])
        if path:
            self.load_workflow_path(path)

    def load_workflow_path(self, path):
        try:
            data = load_json_file(path)
        except MapFileError as e:
            messagebox.showerror("Cannot use this workflow file", f"{os.path.basename(path)}\n\n{e}",
                                 parent=self.root)
            return
        self.last_dir = os.path.dirname(path)
        self.wf_data, self.wf_path = data, path
        self.gen_tab.refresh()

    def on_close(self):
        if not self.confirm_discard():
            return
        self.disconnect()
        self.root.destroy()


def main():
    if sys.platform == "win32":
        try:                                    # sharp text on high-DPI screens
            import ctypes
            ctypes.windll.shcore.SetProcessDpiAwareness(1)
        except Exception:
            pass
    root = tk.Tk()
    App(root)
    root.mainloop()


if __name__ == "__main__":
    main()