#!/usr/bin/env python3
"""Test wrapper for RfidReaderMethods. Run: python3 test_rfid.py
Hold a tag near the reader. Ctrl+C to quit."""
import time

from RfidReaderMethods import (
    rfid,
    RFID_POST,
    RFIDHandler,
    RFID_get_last_tag,
    RFID_get_last_station,
)

# 1. POST: open the port and check it
if RFID_POST():
    print("[TEST] POST ok")
else:
    print("[TEST] POST failed - starting anyway, the reader will keep retrying")

# 2. start the reader thread
RFIDHandler()

# 3. poll, the way the other end will
last_seen_t = None          # timestamp of the last tag we printed
last_status = 0.0

try:
    while True:
        ev = RFID_get_last_tag()
        now = time.monotonic()

        if ev is None:
            if now - last_status > 2.0:
                print("[TEST] no tag read yet")
                last_status = now
        elif ev.t != last_seen_t:            # a fresh frame arrived
            last_seen_t = ev.t
            st = RFID_get_last_station()
            print(f"[TEST] TAG hex={ev.tag_hex}  dec={ev.tag_dec}  "
                f"station={st if st is not None else 'unassigned'}")
            print(f"[TEST] TAG hex={ev.tag_hex}  dec={ev.tag_dec}")
        elif now - last_status > 2.0:        # same old tag, show its age
            print(f"[TEST] last tag {ev.tag_dec}, age {now - ev.t:.1f}s")
            last_status = now

        time.sleep(0.05)                      # poll at 20 Hz
except KeyboardInterrupt:
    print("\n[TEST] stopping")
finally:
    rfid.stop()