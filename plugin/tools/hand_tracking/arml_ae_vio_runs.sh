#!/bin/bash
# Why does a color camera exposure bias stop the VIO? Short runs with a projected background, no hands, device still.
# Each line: name background env... ; output: $HT/results/<label>_<name>/ and $HT/results/<label>.summary
# Usage: arml_ae_vio_runs.sh <label> [seconds]
HT=${HT:-$HOME/handtune}
label=${1:?label}; secs=${2:-30}
default_runs=(
  "black_ae0       black"
  "black_ae-3      black SAI_HAND_AE_COMPENSATION=-3"
  "black_ae+3      black SAI_HAND_AE_COMPENSATION=3"
  "black_ae-1      black SAI_HAND_AE_COMPENSATION=-1"
  "black_ae-3_fps15 black SAI_HAND_AE_COMPENSATION=-3 SAI_HAND_COLOR_FPS=15"
  "black_ae-3_nohand black SAI_HAND_AE_COMPENSATION=-3 NO_HAND_MODELS=1"
  "black_ae0_nohand black NO_HAND_MODELS=1"
  "white_ae-3      white SAI_HAND_AE_COMPENSATION=-3"
)
# RUNS="name bg env...;name bg env..." overrides the list
if [ -n "$RUNS" ]; then IFS=';' read -r -a runs <<< "$RUNS"; else runs=("${default_runs[@]}"); fi
: > "$HT/results/$label.summary"
for entry in "${runs[@]}"; do
  read -r name bg envs <<< "$entry"
  n=${label}_$name
  "$HT/tools/projector_bg.sh" "$bg"; sleep 2
  env $envs "$HT/tools/arml_hand_session.sh" "$n" "$secs" > /dev/null 2>&1
  vio=$(wc -l < "$HT/results/$n/vio.jsonl" 2>/dev/null)
  color=$(grep -o "color: camera.*" "$HT/results/$n/stderr.txt" | tail -1)
  mono=$(grep -o "mono left: .*" "$HT/results/$n/stderr.txt" | tail -1)
  failed=$(grep -o "Pipeline build failed.*" "$HT/results/$n/stderr.txt")
  echo "$name bg=$bg vio_outputs=${vio:-0} hand_results=$(wc -l < "$HT/results/$n/hands.jsonl" 2>/dev/null) | $color | $mono $failed" >> "$HT/results/$label.summary"
  sleep 12  # the OAK needs a moment to enumerate again
done
"$HT/tools/projector_bg.sh" off
echo done >> "$HT/results/$label.summary"
