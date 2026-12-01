#!/bin/bash
# Do the skeleton network and section switching make the networks stop answering more often?
# Interleaved rounds of these conditions, each one arml_nn_death_runs.sh run (idle stress: device still, no hands,
# VIO on; stops at the first network timeout):
#   base      hand networks only (no skeleton network in the pipeline)
#   idle      hands + skeleton network built in but switched off (a hand section)
#   skeleton  skeleton only, hand networks built in but switched off (a skeleton section)
#   both      hands and skeleton at the same time
#   toggle    starts with hands, then switches between hands and skeleton every TOGGLE_S (10) seconds
# Usage: [CONDITIONS="base idle skeleton both toggle"] arml_skeleton_stress_runs.sh <skeleton blob> [rounds] [seconds]
# Needs HT (the hand tracking harness folder with tools/ = plugin/tools/hand_tracking) and BIN (main_depthai).
# Output: one line per run in $HT/results/skeleton_stress.summary (died_at_s, first=palm|skeleton)
HT=${HT:-$HOME/handtune}
blob=${1:?skeleton blob}; rounds=${2:-5}; secs=${3:-150}
all=$HT/results/skeleton_stress.summary
: > "$all"
for round in $(seq 1 "$rounds"); do
  for condition in ${CONDITIONS:-base idle skeleton both}; do
    (
      unset SAI_SKELETON_MODEL SAI_TRACKING SAI_TRACKING_TOGGLE_S
      case $condition in
        idle) export SAI_SKELETON_MODEL=$blob SAI_TRACKING=hands ;;
        skeleton) export SAI_SKELETON_MODEL=$blob SAI_TRACKING=skeleton ;;
        both) export SAI_SKELETON_MODEL=$blob SAI_TRACKING=both ;;
        toggle) export SAI_SKELETON_MODEL=$blob SAI_TRACKING=hands SAI_TRACKING_TOGGLE_S=${TOGGLE_S:-10} ;;
      esac
      "$HT/tools/arml_nn_death_runs.sh" "skel_${condition}_r$round" 1 "$secs"
    )
    grep -v '^done' "$HT/results/skel_${condition}_r$round.summary" | sed "s/^/$condition /" >> "$all"
    # the OAK needs a moment to enumerate again
    sleep 10
  done
done
echo "ALL DONE $(date +%T)" >> "$all"
