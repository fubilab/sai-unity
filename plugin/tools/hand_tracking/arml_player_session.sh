#!/bin/bash
# One hand-quality run of the Unity player on the ARML (same protocol and output as arml_hand_session.sh).
# Usage: arml_player_session.sh <name> <seconds after the first hand result> [player arguments ...]
#   e.g. arml_player_session.sh M_white_mask 95 -handBackground white -handMask 1 -handVisual off -handLabels 0
# Output: $HT/results/<name>/{hands.jsonl,stdout.txt,stderr.txt,Player.log,args.txt}
HT=${HT:-$HOME/handtune}
PLAYER_DIR=${PLAYER_DIR:-"/media/fubilab/nvmedrive/unitybuilds/Hand Tracking Test"}
PLAYER=${PLAYER:-"hand tracking scene.x86_64"}
MONITOR=${MONITOR:-2}
name=${1:?name}; secs=${2:-95}; shift 2
out=$HT/results/$name; rm -rf "$out"; mkdir -p "$out"
export DISPLAY=${DISPLAY:-:0} XAUTHORITY=${XAUTHORITY:-/run/user/$(id -u)/gdm/Xauthority}
export SAI_HAND_LOG="$out/hands.jsonl" SAI_HAND_TRACKING_DEBUG=1
echo "$@" > "$out/args.txt"
env | grep -E '^SAI_' | sort > "$out/env.txt"
echo "$(date +%T) start $name"
cd "$PLAYER_DIR" || exit 1
"./$PLAYER" -monitor "$MONITOR" -screen-fullscreen 1 "$@" > "$out/stdout.txt" 2> "$out/stderr.txt" &
pid=$!
for i in $(seq 1 300); do [ -s "$out/hands.jsonl" ] && break; kill -0 $pid 2>/dev/null || break; sleep 0.3; done
[ -s "$out/hands.jsonl" ] && sleep "$secs"
kill -TERM $pid 2>/dev/null
for i in $(seq 1 30); do kill -0 $pid 2>/dev/null || break; sleep 0.3; done
kill -KILL $pid 2>/dev/null
wait $pid 2>/dev/null
cp "$HOME/.config/unity3d/FuBILab/ARML/Player.log" "$out/Player.log" 2>/dev/null
echo "$(date +%T) done $name"
