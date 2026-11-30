"""Timeline around the first hand tracking stall of a run (arml_hand_session.sh output with SAI_HAND_LOG,
SAI_HAND_DEVICE_STATS, optional SAI_HAND_PALM_ECHO, and the host monitor).

Usage: python analyze_stall.py <run dir> [<run dir> ...]
Prints per run: the device stats (Leon CSS/MSS load, DDR, CMX, heaps, temperature) and host monitor rows of the
last 60 s before the first timeout and after it, the palm inputs sent/echoed per timeout, and kernel log lines.
"""
import csv
import json
import re
import sys
from pathlib import Path

STATS = re.compile(r"leonCSS ([\d.]+)% leonMSS ([\d.]+)% ddr (\d+)/(\d+) kB cmx (\d+)/(\d+) kB heap css (\d+)/(\d+) kB "
                   r"mss (\d+)/(\d+) kB temp ([\d.]+) C")


def load_events(path):
    events, results = [], []
    for line in open(path, errors="ignore"):
        try:
            row = json.loads(line)
        except ValueError:
            continue
        (events if "event" in row else results).append(row)
    return events, results


def fmt_stats(details):
    m = STATS.search(details or "")
    if not m:
        return details or ""
    css, mss, ddr, ddr_t, cmx, cmx_t, hc, hc_t, hm, hm_t, temp = m.groups()
    return (f"CSS {float(css):5.1f}% MSS {float(mss):5.1f}% ddr {int(ddr) // 1024}/{int(ddr_t) // 1024} MB "
            f"cmx {cmx}/{cmx_t} kB heapCSS {int(hc) // 1024}/{int(hc_t) // 1024} MB heapMSS {int(hm) // 1024}/"
            f"{int(hm_t) // 1024} MB {temp} C")


def main():
    for run in map(Path, sys.argv[1:]):
        print(f"=== {run.name}")
        events, results = load_events(run / "hands.jsonl")
        timeouts = [e for e in events if e["event"].endswith("_timeout")]
        start = next((e["wall"] for e in events if e["event"] == "session_start"), None)
        if not timeouts:
            print(f"  no timeout, {len(results)} results")
            t0 = results[-1]["wall"] if results and "wall" in results[-1] else None
        else:
            t0 = timeouts[0]["wall"]
            print(f"  first timeout {t0 - start:.1f} s after start ({timeouts[0]['event']}), "
                  f"{len(results)} results; last result {t0 - results[-1]['wall']:.2f} s before" if results else "")
        if t0 is None:
            continue
        for e in events:
            if e["event"] == "device_stats" and t0 - 60 <= e["wall"] <= t0 + 30:
                print(f"  {e['wall'] - t0:+6.1f} s  device  sent {e['palm_sent']:5d}  {fmt_stats(e['details'])}")
        for e in timeouts:
            print(f"  {e['wall'] - t0:+6.1f} s  {e['event']} #{e['n']}  sent {e['palm_sent']} echoed "
                  f"{e['palm_echoed']}  {fmt_stats(e['details'])}")
        host = run / "host.csv"
        if host.exists():
            rows = list(csv.DictReader(open(host)))
            near = [r for r in rows if t0 - 20 <= float(r["wall"]) <= t0 + 10]
            for r in near[::3]:
                print(f"  {float(r['wall']) - t0:+6.1f} s  host  load {r['load1']} mem {r['mem_avail_mb']} MB cpu "
                      f"{r['cpu_temp_c']} C proc cpu {r['proc_cpu_s']} s rss {r['proc_rss_mb']} MB threads "
                      f"{r['proc_threads']} usb {r['oak_usb']}")
            usb = sorted({r["oak_usb"] for r in rows if r["proc"]})
            print(f"  usb states while running: {usb}")
        kernel = run / "kernel.txt"
        if kernel.exists():
            lines = [l.rstrip() for l in open(kernel, errors="ignore") if l.strip() and "Logs begin" not in l]
            print(f"  kernel log: {len(lines)} lines")
            for l in lines[:15]:
                print("    " + l)


if __name__ == "__main__":
    main()
