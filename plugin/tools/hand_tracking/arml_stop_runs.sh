#!/bin/bash
# Stops running stress batches and the harness on the ARML (by process name, so that it never matches the shell
# that runs it, unlike pkill -f with the script name on the command line).
for pid in $(pgrep -x arml_nn_death_r) $(pgrep -x arml_hand_sessi) $(pgrep -x arml_monitor.sh); do
  kill "$pid" 2>/dev/null
done
pkill -INT -x main_depthai
sleep 2
pkill -KILL -x main_depthai
pgrep -l -x main_depthai || echo "no harness running"
