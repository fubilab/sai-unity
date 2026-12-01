"""Runs on the ARML: streams the annotated preview frames of main_depthai (SAI_PREVIEW_FILE) to stdout, for
remote_preview.py on another machine (over ssh). Each frame: 4-byte big-endian length + zlib-compressed PPM.

Usage: python3 preview_stream.py /dev/shm/sai_preview.ppm
"""
import os
import struct
import sys
import time
import zlib

path = sys.argv[1]
last = None
out = sys.stdout.buffer
while True:
    try:
        stamp = os.stat(path).st_mtime_ns
    except FileNotFoundError:
        stamp = None
    if stamp is not None and stamp != last:
        last = stamp
        try:
            with open(path, "rb") as f:
                data = zlib.compress(f.read(), 1)
            out.write(struct.pack(">I", len(data)))
            out.write(data)
            out.flush()
        except (FileNotFoundError, BrokenPipeError):
            if not os.path.exists(path):
                continue
            sys.exit(0)
    time.sleep(0.05)
