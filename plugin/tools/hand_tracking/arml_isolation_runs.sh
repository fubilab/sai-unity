#!/bin/bash
# Isolation runs of the OAK pipeline on the ARML, no Unity: the device must be still and no hands in view.
# Output: /tmp/harness/results/<run>/{stdout.txt,stderr.txt,vio.jsonl,hands.jsonl}
H=/tmp/harness
B="/media/fubilab/nvmedrive/unitybuilds/Hand Tracking Test/hand tracking scene_Data/StreamingAssets/HandTracking"
SECONDS_PER_RUN=${SECONDS_PER_RUN:-240}
COOL=${COOL:-75}
MASK="0.314,0.347,0.700,0.748"
mkdir -p $H/results
export LD_LIBRARY_PATH=$H
run() {  # name, hand(0/1), mask(0/1), colorfps, fastvio
  local name=$1 hand=$2 mask=$3 fps=$4 fast=$5
  local out=$H/results/$name; rm -rf "$out"; mkdir -p "$out"
  (
    export SAI_RECORD_DIR="$out" SAI_RECORD_NO_COLOR=1 SAI_RUN_SECONDS=$SECONDS_PER_RUN SAI_HAND_NO_DEPTH=1 SAI_HAND_COLOR_FPS=$fps \
           SAI_USE_STEREO=1 SAI_USE_FEATURE_TRACKER=1 SAI_FAST_VIO=$fast SAI_LOW_LATENCY=1 SAI_HAND_TRACKING_DEBUG=1
    [ "$mask" = 1 ] && export SAI_VIO_TRACKER_MASKS="$MASK"
    if [ "$hand" = 1 ]; then
      export SAI_HAND_LOG="$out/hands.jsonl"
      timeout $((SECONDS_PER_RUN + 40)) $H/main_depthai "$B/palm_detection_sh4.blob" "$B/hand_landmark_full_sh4.blob" > "$out/stdout.txt" 2> "$out/stderr.txt"
    else
      timeout $((SECONDS_PER_RUN + 40)) $H/main_depthai > "$out/stdout.txt" 2> "$out/stderr.txt"
    fi
  )
  echo "$(date +%T) finished $name (hand=$hand mask=$mask fps=$fps fastvio=$fast)" >> $H/results/progress.txt
  sleep $COOL
}
: > $H/results/progress.txt
run A_vio_only        0 0 15 0
run B_hand            1 0 15 0
run C_hand_mask       1 1 15 0
run D_vio_mask        0 1 15 0
run E_hand_fps10      1 0 10 0
echo "$(date +%T) all done" >> $H/results/progress.txt
