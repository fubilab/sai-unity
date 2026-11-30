"""Per-phase summary of hand-quality runs from arml_hand_session.sh (no numpy needed).
Usage: python3 analyze_hand_session.py <results dir> <run> [<run> ...]
Phases follow the protocol in arml_hand_session.sh, counted from the first hand result."""
import json
import re
import statistics as st
import sys
from pathlib import Path

PHASES = [("none", 0, 10, 0), ("right", 10, 30, 1), ("left", 30, 50, 1), ("both", 50, 70, 2), ("gestures", 70, 90, 1)]


def pct(values, q):
    if not values:
        return float("nan")
    s = sorted(values)
    return s[min(len(s) - 1, int(q * len(s)))]


def load(path):
    rows = []
    if path.exists():
        for line in open(path, errors="ignore"):
            try:
                row = json.loads(line)
                if "event" not in row:  # timeouts and session starts, not results
                    rows.append(row)
            except ValueError:
                pass
    return rows


root = Path(sys.argv[1])
for run in sys.argv[2:]:
    r = root / run
    rows = load(r / "hands.jsonl")
    vio = load(r / "vio.jsonl")
    err = (r / "stderr.txt").read_text(errors="ignore") + (r / "stdout.txt").read_text(errors="ignore")
    temps = [float(x) for x in re.findall(r"temp ([0-9.]+) C", err)]
    leon = [float(x) for x in re.findall(r"leonCSS ([0-9.]+)%", err)]
    print(f"\n=== {run}: {len(rows)} hand results, {len(vio)} VIO outputs; IMU-buffer warnings {err.count('IMU buffer max size')}, "
          f"timeouts {err.count('timed out')}, temp {min(temps, default=0):.0f}-{max(temps, default=0):.0f} C, "
          f"LEON median {st.median(leon) if leon else float('nan'):.0f}%")
    if not rows:
        continue
    t0 = rows[0]["dev"]
    end = rows[-1]["dev"] - t0
    if vio:
        h = [v["host"] for v in vio]
        gaps = [b - a for a, b in zip(h, h[1:])]
        print(f"    VIO {len(vio) / max(h[-1], 1):.0f}/s, gaps > 0.3 s: {sum(g > 0.3 for g in gaps)}; hand results until {end:.0f} s")
    print("    phase     res/s  hand%  want%  2hands%  lat p50/p90 ms  palm_ms lm_ms  lm_score p50  palm runs  false cand.")
    for name, a, b, want in PHASES:
        ph = [x for x in rows if a <= x["dev"] - t0 < b]
        if not ph:
            continue
        n = len(ph)
        with_hand = sum(bool(x["hands"]) for x in ph)
        enough = sum(len(x["hands"]) >= want for x in ph) if want else sum(not x["hands"] for x in ph)
        two = sum(len(x["hands"]) >= 2 for x in ph)
        lat = [x["latency_ms"] for x in ph]
        palm_ms = [x["palm_ms"] for x in ph if x["palm"] and x["palm_ms"] > 0]
        lm_ms = [x["lm_ms"] for x in ph if x["lm_ms"] > 0]
        scores = [hd["lm_score"] for x in ph for hd in x["hands"]]
        print(f"    {name:9s} {n / (b - a):5.1f}  {100 * with_hand / n:5.0f}  {100 * enough / n:5.0f}  {100 * two / n:6.0f}   "
              f"{pct(lat, .5):5.0f}/{pct(lat, .9):<5.0f}      {pct(palm_ms, .5):5.0f} {pct(lm_ms, .5):5.0f}  "
              f"{pct(scores, .5):9.2f}     {sum(x['palm'] for x in ph):6d}  {sum(x.get('skipped', 0) for x in ph):6d}")
