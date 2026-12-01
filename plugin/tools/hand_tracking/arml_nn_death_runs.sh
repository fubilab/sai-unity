#!/bin/bash
# Repeated idle runs to measure how often the hand networks die (palm detection timeouts that never recover).
# Device still, no hands in view. Usage: arml_nn_death_runs.sh <label> <runs> [seconds per run]
# Settings via env (e.g. SAI_HAND_LM_THREADS=1). Stress defaults: rejection memory off, palm threshold 30 %,
# so that the landmark network runs on false candidates right after almost every palm run.
# AFTER_DEATH_S (3): seconds to keep running after the first timeout, e.g. 20 to log the first ten timeouts
# with SAI_HAND_PALM_ECHO=1.
# Output: $HT/results/<label>_<i>/ and one line per run in $HT/results/<label>.summary
HT=${HT:-$HOME/handtune}
label=${1:?label}; runs=${2:-4}; secs=${3:-120}
export SAI_HAND_REJECT_MEMORY_MS=${SAI_HAND_REJECT_MEMORY_MS:-0} SAI_HAND_PALM_THRESHOLD=${SAI_HAND_PALM_THRESHOLD:-30}
: > "$HT/results/$label.summary"
for i in $(seq 1 "$runs"); do
  name=${label}_$i
  "$HT/tools/arml_hand_session.sh" "$name" "$secs" > /dev/null 2>&1 &
  start=$(date +%s); died=""
  while kill -0 $! 2>/dev/null; do
    sleep 1
    if grep -q "timed out" "$HT/results/$name/stderr.txt" 2>/dev/null; then
      died=$(( $(date +%s) - start )); sleep "${AFTER_DEATH_S:-3}"; pkill -INT -x main_depthai; wait; break
    fi
  done
  wait
  lm=$(grep -c '"lm_ms":[1-9]' "$HT/results/$name/hands.jsonl" 2>/dev/null)
  # which network stopped answering first (palm detection or the skeleton network, SAI_SKELETON_MODEL)
  first=$(grep -m1 -oE "palm detection timed out|skeleton inference timed out" "$HT/results/$name/stderr.txt" 2>/dev/null | cut -d' ' -f1)
  skeleton=$(grep '\[sai-skeleton\] wall' "$HT/results/$name/stderr.txt" 2>/dev/null | tail -1 | grep -oE "answered [0-9]+" | cut -d' ' -f2)
  echo "$name died_at_s=${died:-none} first=${first:-none} results=$(grep -c '"seq"' "$HT/results/$name/hands.jsonl") landmark_runs=$lm skeleton_answered=${skeleton:-0}" >> "$HT/results/$label.summary"
  sleep 10
done
echo done >> "$HT/results/$label.summary"
