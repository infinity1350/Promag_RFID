#!/usr/bin/env python3
"""Read Promag GP30 serial ASCII frames: STX(02) DATA CR LF ETX(03), 9600 8N1.

Usage: python3 gp30_read.py [port]      (default /dev/ttyUSB0)
Install: pip install pyserial
"""
import sys
import time
import serial

PORT = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyUSB0"
STX, ETX = 0x02, 0x03

ser = serial.Serial(PORT, 9600, bytesize=8, parity="N", stopbits=1, timeout=0.2)
print(f"Listening on {PORT} @ 9600 8N1 - present a tag (Ctrl+C to quit)")

buf = bytearray()
in_frame = False
counter = 0

try:
    while True:
        for b in ser.read(64):
            if b == STX:                  # start of a new frame
                buf.clear()
                in_frame = True
            elif b == ETX and in_frame:   # end of frame
                data = bytes(buf).rstrip(b"\r\n").decode("ascii", errors="replace")
                try:
                    as_int = int(data, 16)
                except ValueError:
                    as_int = None
                counter += 1    
                print(f"{time.strftime('%H:%M:%S')}  tag={data!r}  int={as_int}  count={counter}")
                in_frame = False
            elif in_frame:      
                buf.append(b)
except KeyboardInterrupt:
    pass
finally:
    ser.close()