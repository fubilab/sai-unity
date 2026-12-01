"""Live view of the ARML camera with the detected skeleton, on this PC.

Shows the annotated preview frames that main_depthai writes on the ARML (SAI_PREVIEW_FILE): the camera image, the
skeleton (cyan bones, red joints with a score >= 0.3), the crop the network looks at (yellow) and a border that is green
while a person is found and red when not. The status line comes from the frame.

Usage (Windows, Python 3 with Tk):
  python remote_preview.py [--host fubilab@192.168.137.150] [--key ~/.ssh/arml_claude]
         [--file /dev/shm/sai_preview.ppm] [--stream /media/fubilab/nvmedrive/posebench/tools_now/skeleton_tracking/preview_stream.py]
         [--scale 1.5]
Close the window (or Esc) to stop.
"""
import argparse
import os
import struct
import subprocess
import threading
import time
import tkinter as tk
import zlib

parser = argparse.ArgumentParser()
parser.add_argument("--host", default="fubilab@192.168.137.150")
parser.add_argument("--key", default=os.path.expanduser("~/.ssh/arml_claude"))
parser.add_argument("--file", default="/dev/shm/sai_preview.ppm")
parser.add_argument("--stream", default="/media/fubilab/nvmedrive/posebench/tools_now/skeleton_tracking/preview_stream.py")
parser.add_argument("--scale", type=float, default=1.5)
args = parser.parse_args()

latest = {"ppm": None, "time": 0.0}
lock = threading.Lock()


def reader():
    """Reads frames from the ARML; reconnects when the stream ends (e.g. between runs)."""
    while True:
        command = ["ssh", "-i", args.key, "-o", "BatchMode=yes", "-o", "ConnectTimeout=8", args.host,
                   "python3 " + args.stream + " " + args.file]
        process = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
        try:
            while True:
                header = process.stdout.read(4)
                if len(header) < 4:
                    break
                (size,) = struct.unpack(">I", header)
                data = process.stdout.read(size)
                if len(data) < size:
                    break
                with lock:
                    latest["ppm"] = zlib.decompress(data)
                    latest["time"] = time.time()
        finally:
            process.kill()
        time.sleep(1.0)


def status_of(ppm):
    # second line of the PPM header: "# <status>"
    lines = ppm.split(b"\n", 2)
    return lines[1][2:].decode(errors="replace") if len(lines) > 1 and lines[1].startswith(b"#") else ""


root = tk.Tk()
root.title("ARML skeleton preview")
root.configure(bg="black")
label = tk.Label(root, bg="black")
label.pack()
status = tk.Label(root, bg="black", fg="white", font=("Consolas", 14), anchor="w")
status.pack(fill="x")
root.bind("<Escape>", lambda _event: root.destroy())
shown = {"image": None, "time": 0.0}


def refresh():
    with lock:
        ppm, stamp = latest["ppm"], latest["time"]
    if ppm is not None and stamp != shown["time"]:
        image = tk.PhotoImage(data=ppm)
        if args.scale != 1.0:
            factor = int(round(args.scale * 2))
            image = image.zoom(factor, factor).subsample(2, 2)
        label.configure(image=image)
        shown["image"], shown["time"] = image, stamp
        status.configure(text=status_of(ppm), fg="white")
    elif ppm is None or time.time() - stamp > 2.0:
        status.configure(text="waiting for frames from the ARML (is the harness running with SAI_PREVIEW_FILE?)",
                         fg="orange")
    root.after(50, refresh)


threading.Thread(target=reader, daemon=True).start()
refresh()
root.mainloop()
