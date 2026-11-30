import collections
import json
import re
import sys
from pathlib import Path

import numpy as np

d = Path(sys.argv[1])
for run in ["A_vio_only", "B_hand", "C_hand_mask", "D_vio_mask", "E_hand_fps10"]:
    r = d / run
    err = (r / "stderr.txt").read_text(errors="ignore")
    out = (r / "stdout.txt").read_text(errors="ignore")
    imu = err.count("IMU buffer max size") + out.count("IMU buffer max size")
    key = err.count("missing key frame") + out.count("missing key frame")
    timeouts = err.count("timed out")
    temps = [float(x) for x in re.findall(r"temp ([0-9.]+) C", err)]
    leon = [float(x) for x in re.findall(r"leonCSS ([0-9.]+)%", err)]
    vio = []
    for line in open(r / "vio.jsonl"):
        try:
            vio.append(json.loads(line))
        except Exception:
            pass
    host = np.array([v["host"] for v in vio])
    p = np.array([v["p"] for v in vio])
    status = collections.Counter(v["status"] for v in vio)
    print(f"\n=== {run}: {len(vio)} VIO outputs over {host[-1]:.0f} s ({len(vio) / host[-1]:.0f}/s), status {dict(status)}")
    print(f"    warnings: IMU buffer {imu}, missing key frame {key}, NN timeouts {timeouts}; device temp {min(temps):.0f}-{max(temps):.0f} C, LEON load median {np.median(leon):.0f}%")
    gaps = np.diff(host)
    print(f"    VIO output gaps > 0.3 s: {int(np.sum(gaps > 0.3))}, longest {gaps.max():.2f} s")
    dist = np.linalg.norm(p - p[0], axis=1)
    print("    drift from start (m) at 30/60/120/180/end s: " + " ".join(
        f"{dist[np.searchsorted(host, t)]:.3f}" for t in (30, 60, 120, 180) if t < host[-1]) + f" / {dist[-1]:.3f}  (max {dist.max():.3f})")
    # speed
    dt = np.maximum(np.diff(host), 1e-3)
    sp = np.linalg.norm(np.diff(p, axis=0), axis=1) / dt
    print(f"    speed: median {np.median(sp):.3f} m/s, p99 {np.percentile(sp, 99):.2f} m/s")
    first_imu = [m.start() for m in re.finditer("IMU buffer max size", err)]
    if imu:
        # where in the run: fraction of the stderr text (rough)
        print(f"    first IMU warning at {100 * first_imu[0] / max(len(err), 1):.0f}% of the log" if first_imu else "")
    hj = r / "hands.jsonl"
    if hj.exists():
        rows = []
        for line in open(hj):
            try:
                row = json.loads(line)
                if "event" not in row:  # timeouts and session starts, not results
                    rows.append(row)
            except Exception:
                pass
        if rows:
            t = np.array([x["dev"] for x in rows]); t -= t[0]
            print(f"    hand results: {len(rows)} over {t[-1]:.0f} s ({len(rows) / max(t[-1], 1):.1f}/s), results with a hand {sum(bool(x['hands']) for x in rows)}, "
                  f"skipped candidates {sum(x.get('skipped', 0) for x in rows)}, last result at {t[-1]:.0f} s")
            gaps = np.diff(t)
            print(f"    hand result gaps > 1 s: {int(np.sum(gaps > 1.0))}, longest {gaps.max():.1f} s")
