#!/bin/bash
# Shows the pose protocol of arml_hand_session.sh on the ARML screen, synced to the first hand result.
# Usage (on the ARML desktop): hand_cue.sh <results/run dir>
f="$1/hands.jsonl"
echo "Waiting for the camera..."
until [ -s "$f" ]; do sleep 0.2; done
start=$(date +%s)
phase() { case $1 in
  [0-9]) echo "NO HANDS";;
  1[0-9]|2[0-9]) echo "RIGHT hand open, move slowly";;
  3[0-9]|4[0-9]) echo "LEFT hand open, move slowly";;
  5[0-9]|6[0-9]) echo "BOTH hands";;
  7[0-9]|8[0-9]) echo "RIGHT hand gestures: fist, peace, pinch, thumbs up";;
  *) echo "DONE, hands down";; esac; }
while :; do
  t=$(( $(date +%s) - start ))
  clear; printf "\n\n   %3d s\n\n   %s\n" "$t" "$(phase $t)"
  [ $t -ge 90 ] && { sleep 3; exit; }
  sleep 0.5
done
