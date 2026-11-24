#!/bin/bash
# One hand-quality run of the harness on the ARML (no Unity). Usage:
#   arml_hand_session.sh <name> [seconds]      extra settings via env, e.g. SAI_HAND_PALM_THRESHOLD=40 arml_hand_session.sh thr40
# Output: $HT/results/<name>/{stdout.txt,stderr.txt,vio.jsonl,hands.jsonl,env.txt}; analyse with analyze_hand_session.py.
# Protocol (same poses every run, device still): 0-10 s no hands, 10-30 right hand open and moving slowly,
# 30-50 left hand, 50-70 both hands, 70-90 right hand gestures (fist, peace, pinch, thumbs up).
HT=${HT:-$HOME/handtune}
BIN=${BIN:-$HT/build/main_depthai}
MODELS=${MODELS:-$HT/models}
LANDMARK=${LANDMARK:-hand_landmark_full_sh4.blob}
SAI=${SAI:-/media/fubilab/nvmedrive/spectacular/spectacularAI_depthaiPlugin_cpp_non-commercial_1.39.0/Linux_Ubuntu_x86-64/lib}
name=${1:?name}; secs=${2:-90}
out=$HT/results/$name; rm -rf "$out"; mkdir -p "$out"
export LD_LIBRARY_PATH=$SAI
export SAI_RECORD_DIR="$out" SAI_RECORD_NO_COLOR=${SAI_RECORD_NO_COLOR:-1} SAI_RUN_SECONDS=$secs SAI_HAND_LOG="$out/hands.jsonl"
export SAI_HAND_NO_DEPTH=${SAI_HAND_NO_DEPTH:-1} SAI_LOW_LATENCY=${SAI_LOW_LATENCY:-1} SAI_HAND_TRACKING_DEBUG=1
env | grep -E '^(SAI_|DEPTHAI_|LANDMARK=)' | sort > "$out/env.txt"
echo "LANDMARK=$LANDMARK" >> "$out/env.txt"
echo "$(date +%T) start $name ($secs s)"
timeout $((secs + 40)) "$BIN" "$MODELS/palm_detection_sh4.blob" "$MODELS/$LANDMARK" > "$out/stdout.txt" 2> "$out/stderr.txt"
echo "$(date +%T) done $name (exit $?)"
