#!/bin/bash
# Skeleton session on the ARML with a live preview (watch it on another PC with remote_preview.py).
# Usage: arml_skeleton_session.sh <name> [seconds] [record 0|1]
#   record 0 (default): preview only, to check framing and detection before recording
#   record 1: also records the colour frames (color.raw, ~20 MB/s at 30 fps) for the model check and replays
# Needs HT (harness folder with tools/ and results/), BIN (main_depthai) and SKELETON_MODEL (blob).
# Output: $HT/results/<name>/ (stdout, stderr, vio.jsonl, skeleton.jsonl, color.raw when recording)
HT=${HT:?HT}; BIN=${BIN:?BIN}; SKELETON_MODEL=${SKELETON_MODEL:?SKELETON_MODEL}
name=${1:?name}; secs=${2:-60}; record=${3:-0}
out=$HT/results/$name
export SAI_SKELETON_MODEL=$SKELETON_MODEL SAI_SKELETON_LOG=$out/skeleton.jsonl SAI_TRACKING=skeleton
export SAI_PREVIEW_FILE=${SAI_PREVIEW_FILE:-/dev/shm/sai_preview.ppm} NO_HAND_MODELS=1 MONITOR=0
[ "$record" = 1 ] && export RECORD_COLOR=1
BIN=$BIN "$HT/tools/arml_hand_session.sh" "$name" "$secs"
rm -f "$SAI_PREVIEW_FILE"
echo "skeleton results $(grep -c '"seq"' "$out/skeleton.jsonl" 2>/dev/null), with a person $(grep -c '"person":1' "$out/skeleton.jsonl" 2>/dev/null)"
