import serial
import time
import ShareGlobalParams
from dataclasses import dataclass
from enum import Enum
import threading
import re
import sys

# ----------------------SERIAL PARAMETERS--------------------
PORT = "/dev/ttyUSB0"
PARITY = "N"
BYTESIZE = 8


class IdMode(Enum):
    FULL_40 = "full_40"   # int of all 10 hex chars -> 365081105164
    LOW_32  = "low_32"    # last 8 hex chars only    -> 8885004
    
@dataclass(frozen=True)
class RFIDConfig:
    baud : int = 9600
    stx : int = 0x02
    etx : int = 0x03
    data_len : int = 10
    id_mode: IdMode = IdMode.LOW_32
    debounce_s: float = 0.5
    timeout_s: float = 0.2
    
@dataclass(frozen=True)
class TagEvent:
    tag_hex: str
    tag_dec: int
    t: float    
    
_HEX_RE = re.compile(r"^[0-9A-Fa-f]+$")

def _explain(e) -> str:
    s = str(e).lower()  
    if "does not exist was specified" in s:
        return "port listed but unusable (adapter unplugged or bad driver)"
    if "[errno 2]" in s or "filenotfound" in s or "cannot find the file" in s:
        return "port not found (wrong name, or adapter not plugged in)"
    if "exclusively lock" in s or "[errno 11]" in s or "[errno 16]" in s:
        return "port busy (another program or reader has it open)"
    if "[errno 13]" in s or "permission" in s or "access is denied" in s:
        return "access denied (port in use by another program; on Linux add user to 'dialout')"
    return "unknown open error"


def hex_to_decimal(data: str, cfg: RFIDConfig):
    """Return (hex_str, decimal) or None if the data is malformed."""
    data = data.strip()
    if len(data) != cfg.data_len or not _HEX_RE.match(data):
        return None
    if cfg.id_mode is IdMode.LOW_32:
        return data.upper(), int(data[-8:], 16)
    return data.upper(), int(data, 16)       # FULL_40 (default)
        

class RFIDReader:
    
    def __init__(self, port=PORT, cfg : RFIDConfig = RFIDConfig()):
        self.port = port
        self.cfg = cfg
        
        self._ser = None
        self._thread = None
        self._stop = threading.Event()
        self._lock = threading.Lock()
        
        self._last_hex = None
        self._last_time = 0.0
        self._latest = None
        
        self._state = "CREATED"
        self._frames = 0
        self._malformed = 0
        self._reconnects = 0
        self._last_error = None
        self._ever_connected = False
        self._life_lock = threading.Lock()
        
    def close(self):
        if self._ser is not None:
            try:
                self._ser.close()
            except (serial.SerialException, OSError):
                pass
        self._ser = None
    
    def open(self) -> bool:
        self.close()
        first = not self._ever_connected
        print(f"[INFO] Connecting to RFID sensor on {self.port}..." if first
            else f"[INFO] Reconnecting to RFID sensor on {self.port}...")
        ser = None
        try:
            kw = {} if sys.platform == "win32" else {"exclusive": True}
            ser = serial.Serial(
                port=self.port, baudrate=self.cfg.baud,
                bytesize=serial.EIGHTBITS, parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE, timeout=self.cfg.timeout_s, **kw,
            )
            
            ser.reset_input_buffer()
        except (serial.SerialException, OSError, ValueError) as e:
            if ser is not None:                       # opened but failed afterwards: don't leak it
                try:
                       ser.close()
                except (serial.SerialException, OSError):
                    pass
            self._ser = None
            msg = f"open {self.port}: {_explain(e)} [{e}]"
            with self._lock:
                changed = (msg != self._last_error)
                self._state = "FAULT"
                self._last_error = msg
            if changed:
                print(f"[ERROR] RFID sensor: {msg}")
            return False

        self._ser = ser                               # only now is it "the" port
        if not first:
            self._reconnects += 1
        self._ever_connected = True
        with self._lock:
            self._state = "OPEN"
            self._last_error = None
        print("[INFO] RFID sensor connected")
        return True
    
    def _run(self):
        try:
            self._serial_reader_loop()
        except BaseException as e:
            print(f"[FATAL] RFID thread died: {e!r}")
            with self._lock:
                self._state = "DEAD"
    
    def is_alive(self):
        return self._thread is not None and self._thread.is_alive()
        
    def _handle_frame(self, raw: bytes):
        text = raw.decode("ascii", errors="ignore").strip()
        res = hex_to_decimal(text, self.cfg)
        if res is None:
            self._malformed += 1
            return
        self._frames += 1
        ev = TagEvent(res[0], res[1], time.monotonic())
        with self._lock:
            self._latest = ev
            
    def get_last_tag(self):
        with self._lock:    
            return self._latest              # previous tag if nothing new, None before the first
    
    def _serial_reader_loop(self):
        buf = bytearray()
        in_frame = False
        max_len = self.cfg.data_len + 4

        try:
            while not self._stop.is_set():
                try:
                    # 1. no port -> connect; a failed open never falls through to read
                    if self._ser is None:
                        with self._lock:
                            self._state = "RECONNECTING" if self._ever_connected else "CONNECTING"
                        if not self.open():
                            self._stop.wait(1.0)         # retry in 1 s, wakes early on stop()
                            continue
                        with self._lock:
                            self._state = "RUNNING"

                    # 2. read (local copy, so it can't become None mid-line)
                    ser = self._ser
                    try:
                        data = ser.read(64)
                    except (serial.SerialException, OSError) as e:
                        with self._lock:
                            self._state = "FAULT"
                            self._last_error = f"read: {e}"
                        print(f"[ERROR] RFID read failed: {e}")
                        self.close()                     # next pass reconnects
                        buf.clear(); in_frame = False
                        continue

                    # 3. frame parser
                    for b in data:
                        if b == self.cfg.stx:
                            buf.clear()
                            in_frame = True
                        elif b == self.cfg.etx and in_frame:
                            in_frame = False
                            self._handle_frame(bytes(buf))
                        elif in_frame:
                            buf.append(b)
                            if len(buf) > max_len:
                                buf.clear(); in_frame = False
                                self._malformed += 1

                except Exception as e:                   # keep the thread alive
                    with self._lock:
                        self._state = "FAULT"
                        self._last_error = f"loop: {e!r}"
                    print(f"[ERROR] RFID loop: {e!r}")
                    self.close()
                    buf.clear(); in_frame = False
                    self._stop.wait(1.0)
        finally:
            self.close()                                 # port always closed on exit
            with self._lock:
                self._state = "STOPPED"
                                        
    def start(self):
        with self._life_lock:
            t = self._thread
            if t is not None and t.is_alive():
                if self._stop.is_set():
                    return
                t.join(timeout=2.0)
                if t.is_alive():
                    print("[RFID][ERROR] RFID thread is already running cannot start another instance")
                    return
            self._stop.clear()
            with self._lock:
                self._state = "RUNNING"
            self._thread = threading.Thread(target=self._run,name="RFID_reader", daemon=True)
            self._thread.start()
    
    def stop(self):
        with self._life_lock:
            self._stop.set()
            t = self._thread
        if t is not None:
            t.join(timeout=2.0)
            if t.is_alive():
                print("[WARN] RFID thread did not stop in time")
                return                              # it still owns the port; its finally will close it
        self.close()                                # no thread, or it's dead: safe to close here
        with self._lock:
            self._state = "STOPPED"
    
    @property
    def state(self):
        with self._lock:
            return self._state
                
rfid = RFIDReader(port=PORT)

def RFIDHandler():
    rfid.start() 
    
def RFID_POST() -> bool:
    if rfid.is_alive():
        rfid._state = "RUNNING"
        return rfid.state
    return rfid.open()

def RFID_get_last_tag():
    print(f"[DEBUG] RFID_get_last_tag() called, last tag: {rfid.get_last_tag()}")
    return rfid.get_last_tag()

def RFID_get_last_station():
    """Station id of the last tag read, or None (no tag yet, or tag not in the directory)."""
    ev = rfid.get_last_tag()
    if ev is None:
        return None
    for station, tag in ShareGlobalParams.GetStationDirectory().items():
        if tag == ev.tag_dec:
            return station
    return None

def RFID_get_tag_age():
    """Seconds since the last tag was read, or None if none yet."""
    ev = rfid.get_last_tag()
    return None if ev is None else time.monotonic() - ev.t
