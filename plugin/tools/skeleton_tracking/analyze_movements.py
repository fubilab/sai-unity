"""Movement check of a cued skeleton recording: the measures the Unity SkeletonMovementDetector uses, per cue window.

Usage: python analyze_movements.py <skeleton.jsonl> <cues.tsv> [--offset 0] [--width 640 --height 360 --min-score 0.3]
  --offset: seconds the clock of the ARML (skeleton.jsonl) is ahead of the PC that spoke the cues.
  skeleton.jsonl: SAI_SKELETON_LOG; cues.tsv: "wall_seconds<TAB>cue" lines written by skeleton_cues.ps1 (same clock).
For each cue window it prints the median of: right/left arm = wrist above its shoulder, right/left leg = knee above the
other knee, both in torso lengths along the body's up direction (hips -> shoulders); and how many results had the
joints visible. Compare with SkeletonMovementSettings (arm enter 0.15 / exit 0.05, leg enter 0.25 / exit 0.12).
"""
import argparse
import json

import numpy as np

J = dict(nose=0, lsho=5, rsho=6, lwri=9, rwri=10, lhip=11, rhip=12, lkne=13, rkne=14)

parser = argparse.ArgumentParser()
parser.add_argument("log")
parser.add_argument("cues")
parser.add_argument("--offset", type=float, default=0.0)
parser.add_argument("--width", type=float, default=640)
parser.add_argument("--height", type=float, default=360)
parser.add_argument("--min-score", type=float, default=0.3)
args = parser.parse_args()

rows = [json.loads(line) for line in open(args.log) if line.startswith("{\"seq\"")]
cues = [(float(line.split("\t")[0]) + args.offset, line.split("\t")[1].strip()) for line in open(args.cues) if "\t" in line]


def measures(row):
    j = np.asarray(row["joints"]).reshape(17, 3)
    p = j[:, :2] * [args.width, args.height]
    v = j[:, 2] >= args.min_score
    out = {}
    if not (v[J["lsho"]] and v[J["rsho"]] and v[J["lhip"]] and v[J["rhip"]]):
        return out
    axis = (p[J["lsho"]] + p[J["rsho"]]) / 2 - (p[J["lhip"]] + p[J["rhip"]]) / 2
    torso = np.linalg.norm(axis)
    if torso < 1e-3:
        return out
    up = axis / torso

    def above(a, b):
        return float(np.dot(p[J[a]] - p[J[b]], up) / torso) if v[J[a]] and v[J[b]] else None

    out["right arm"] = above("rwri", "rsho")
    out["left arm"] = above("lwri", "lsho")
    out["right leg"] = above("rkne", "lkne")
    out["left leg"] = above("lkne", "rkne")
    return out


print("median/p90 per window, in torso lengths")
print(f"{'cue':45s} {'n':>4s}  {'right arm':>14s} {'left arm':>14s} {'right leg':>14s} {'left leg':>14s}")
for i, (start, cue) in enumerate(cues):
    end = cues[i + 1][0] if i + 1 < len(cues) else start + 3
    window = [measures(r) for r in rows if start + 1.0 <= r["wall"] < end]  # 1 s to react
    cells = []
    for key in ("right arm", "left arm", "right leg", "left leg"):
        values = [m[key] for m in window if m.get(key) is not None]
        cells.append(f"{np.median(values):+.2f}/{np.percentile(values, 90):+.2f}" if values else "-")
    print(f"{cue[:45]:45s} {len(window):4d}  " + " ".join(f"{c:>14s}" for c in cells))
