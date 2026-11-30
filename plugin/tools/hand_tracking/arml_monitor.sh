#!/bin/bash
# Host side monitor for hand tracking stall hunts on the ARML. Usage: arml_monitor.sh <out dir> [interval s]
# Writes <out>/host.csv every interval: wall clock, load, free memory, CPU temperature, the main_depthai (or player)
# process's CPU time, memory and threads, and whether the OAK is on USB 3 or 2, and <out>/kernel.txt with the kernel
# log (USB resets and disconnects). Runs until killed.
export LC_ALL=C
out=${1:?out dir}; interval=${2:-2}
mkdir -p "$out"
journalctl -k -f -n 0 -o short-precise --no-pager > "$out/kernel.txt" 2>&1 &
jpid=$!
trap 'kill $jpid 2>/dev/null; exit 0' INT TERM
echo "wall,load1,mem_avail_mb,cpu_temp_c,proc,proc_cpu_s,proc_rss_mb,proc_threads,oak_usb" > "$out/host.csv"
hz=$(getconf CLK_TCK)
while true; do
  wall=$(date +%s.%N | cut -c1-14)
  load=$(cut -d' ' -f1 /proc/loadavg)
  mem=$(awk '/MemAvailable/ {print int($2/1024)}' /proc/meminfo)
  temp=$(awk '{printf "%.1f", $1/1000}' /sys/class/thermal/thermal_zone0/temp 2>/dev/null)
  pid=$(pgrep -x main_depthai || pgrep -x "hand tracking s")
  if [ -n "$pid" ]; then
    pid=${pid%%$'\n'*}
    cpu=$(awk -v hz="$hz" '{printf "%.1f", ($14+$15)/hz}' /proc/$pid/stat 2>/dev/null)
    rss=$(awk '/VmRSS/ {print int($2/1024)}' /proc/$pid/status 2>/dev/null)
    thr=$(awk '/Threads/ {print $2}' /proc/$pid/status 2>/dev/null)
    name=$(cat /proc/$pid/comm 2>/dev/null)
  else
    cpu=""; rss=""; thr=""; name=""
  fi
  # 03e7:2485 = booted/unbooted bootloader, 03e7:f63b = running firmware; speed 5000 = USB 3
  usb=""
  for d in /sys/bus/usb/devices/*; do
    [ "$(cat "$d/idVendor" 2>/dev/null)" = 03e7 ] && usb="$usb$(cat "$d/idProduct")@$(cat "$d/speed") "
  done
  echo "$wall,$load,$mem,$temp,$name,$cpu,$rss,$thr,${usb% }" >> "$out/host.csv"
  sleep "$interval"
done
