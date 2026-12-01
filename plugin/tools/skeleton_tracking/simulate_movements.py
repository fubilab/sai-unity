"""Runs the SkeletonMovementDetector rules (same as the Unity C#) over a skeleton log and prints when each movement
starts and ends, relative to spoken cues if given. For tuning SkeletonMovementSettings on a recording.

Usage: python simulate_movements.py <skeleton.jsonl> [--cues cues.tsv --offset 2.0] [--leg-reference hip|knee --outside-image-visible]
       [--arm-enter -0.35 --arm-exit -0.55 --leg-enter -0.35 --leg-exit -0.45 --confirm 2 --min-score 0.3]
Defaults = the Unity defaults (SkeletonMovementSettings, SkeletonTracker.IsJointVisible).
"""
import argparse
import json

import numpy as np

parser = argparse.ArgumentParser()
parser.add_argument("log")
parser.add_argument("--cues")
parser.add_argument("--offset", type=float, default=0.0)
parser.add_argument("--arm-enter", type=float, default=-0.35)
parser.add_argument("--arm-exit", type=float, default=-0.55)
parser.add_argument("--leg-enter", type=float, default=-0.35)
parser.add_argument("--leg-exit", type=float, default=-0.45)
parser.add_argument("--confirm", type=int, default=2)
parser.add_argument("--hidden-hold", type=int, default=8, help="results a movement keeps its state while its joints are hidden")
parser.add_argument("--leg-reference", choices=["knee", "hip"], default="hip",
                    help="leg raised: knee above the other knee, or above its own hip")
parser.add_argument("--outside-image-visible", action="store_true", help="also count joints outside the image (old rule)")
parser.add_argument("--min-score", type=float, default=0.3)
parser.add_argument("--width", type=float, default=640)
parser.add_argument("--height", type=float, default=360)
args = parser.parse_args()

LSHO, RSHO, LWRI, RWRI, LHIP, RHIP, LKNE, RKNE = 5, 6, 9, 10, 11, 12, 13, 14
RULES = {  # movement: (joint, reference joint, arm or leg)
    "LeftArmRaised": (LWRI, LSHO, "arm"), "RightArmRaised": (RWRI, RSHO, "arm"),
    "LeftLegRaised": (LKNE, LHIP if args.leg_reference == "hip" else RKNE, "leg"),
    "RightLegRaised": (RKNE, RHIP if args.leg_reference == "hip" else LKNE, "leg"),
}
rows = [json.loads(line) for line in open(args.log) if line.startswith("{\"seq\"") and "\"person\":1" in line]
cues = []
if args.cues:
    cues = [(float(l.split("\t")[0]) + args.offset, l.split("\t")[1].strip()) for l in open(args.cues) if "\t" in l]

active = {m: False for m in list(RULES) + ["BothArmsRaised"]}
disagree = {m: 0 for m in RULES}
hidden = {m: 0 for m in RULES}
events, lifts = [], 0
for row in rows:
    j = np.asarray(row["joints"]).reshape(17, 3)
    p = j[:, :2] * [args.width, args.height]
    v = j[:, 2] >= args.min_score
    if not args.outside_image_visible:
        v &= (j[:, 0] >= 0) & (j[:, 0] <= 1) & (j[:, 1] >= 0) & (j[:, 1] <= 1)
    body = v[LSHO] and v[RSHO] and v[LHIP] and v[RHIP]
    if body:
        axis = (p[LSHO] + p[RSHO]) / 2 - (p[LHIP] + p[RHIP]) / 2
        torso = np.linalg.norm(axis)
        body = torso > 1e-3
    for movement, (joint, reference, kind) in RULES.items():
        enter = args.arm_enter if kind == "arm" else args.leg_enter
        exit_ = args.arm_exit if kind == "arm" else args.leg_exit
        if body and v[joint] and v[reference]:
            hidden[movement] = 0
            raw = float(np.dot(p[joint] - p[reference], axis / torso) / torso) > (exit_ if active[movement] else enter)
        elif hidden[movement] < args.hidden_hold:
            hidden[movement] += 1
            continue
        else:
            raw = False
        if raw == active[movement]:
            disagree[movement] = 0
            continue
        disagree[movement] += 1
        if disagree[movement] >= args.confirm:
            disagree[movement] = 0
            active[movement] = raw
            events.append((row["wall"], movement, raw))
            if raw and kind == "leg":
                lifts += 1
    both = active["LeftArmRaised"] and active["RightArmRaised"]
    if both != active["BothArmsRaised"]:
        active["BothArmsRaised"] = both
        events.append((row["wall"], "BothArmsRaised", both))


def cue_at(t):
    current = "-"
    for start, cue in cues:
        if start <= t:
            current = cue
    return current


t0 = cues[0][0] if cues else (rows[0]["wall"] if rows else 0.0)
for t, movement, started in events:
    print(f"{t - t0:6.2f} s  {movement:15s} {'start' if started else 'end  '}   (cue: {cue_at(t)})")
print(f"leg lifts: {lifts}")
