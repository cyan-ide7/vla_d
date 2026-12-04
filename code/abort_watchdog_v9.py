"""Abort watchdog for S2 onwards (user's S2 decision, 2026-11-10).

Stall = a 1 s window (consecutive, wall-aligned) in which sim time advances < 0.5 s, from gz world
stats (/world/<w>/stats, ~9.6 Hz, logged by rtf_logger.py): sim advance / wall advance, NOT gz's
instantaneous RTF sample. 100 ms spikes (stats interval with dsim/dreal < 0.5) are logged too.
Abort (ABORT lines):
  * >= 3 stalls within 60 s, counted from takeoff + 40 s;
  * immediately: any 1 s window < 0.3; an A6 gap >= 2 s in the run's resources.csv; a PX4
    estimator warning after takeoff; memory (avail < 2048 MiB or PSI full avg10 > 1 %; swap growth > 100 MiB = WARN); any foreign objective in the relay log.
Usage: python3 abort_watchdog_v9.py <run_dir> <gz_stats_csv> <host_mem_csv> <phase_file> <relay_jsonl>
"""
import csv, json, re, sys, time
from collections import deque
from pathlib import Path

run_dir, stats_p, mem_p, phase_p, relay_p = map(Path, sys.argv[1:6])
GRACE = 40.0
ekf_re = re.compile(r"(WARN|ERROR).*(ekf|EKF|estimator|failsafe|Failsafe|position estimate|height estimate)")


def phase():
    try:
        return phase_p.read_text().strip()
    except OSError:
        return "?"


def out(s):
    print(s, flush=True)


pos = {"stats": 0, "px4": 0, "mem": 0, "relay": 0}
takeoff_t = None
win_start = None
win_first = None  # (wall, sim) of the first sample of the current window
prev = None
stalls = deque()
last_res = None
seen_res = set()
swap0 = None
swap_warned = False
while True:
    # gz stats -> 100 ms spikes and 1 s windows
    if stats_p.exists():
        with open(stats_p) as f:
            f.seek(pos["stats"])
            chunk = f.read()
        complete = chunk[:chunk.rfind("\n") + 1] if "\n" in chunk else ""
        pos["stats"] += len(complete)
        for line in complete.splitlines():
            if line.startswith("wall"):
                continue
            if True:
                try:
                    w, sim, real = (float(x) for x in line.split(",")[:3])
                except ValueError:
                    continue
                if prev is not None and w > prev[0]:
                    r = (sim - prev[1]) / (w - prev[0])
                    if r < 0.5:
                        out(f"SPIKE100ms rtf={r:.2f} at {w:.2f} phase={phase()}")
                prev = (w, sim)
                if win_first is None:
                    win_first = (w, sim)
                elif w - win_first[0] >= 1.0:
                    r = (sim - win_first[1]) / (w - win_first[0])
                    t = win_first[0]
                    since = f"{t - takeoff_t:+.0f}s from takeoff" if takeoff_t else "before takeoff"
                    if r < 0.5:
                        counted = takeoff_t is not None and t >= takeoff_t + GRACE
                        out(f"STALL rtf1s={r:.2f} at {t:.0f} ({since}) phase={phase()} counted={counted}")
                        if counted:
                            stalls.append(t)
                            while stalls and t - stalls[0] > 60.0:
                                stalls.popleft()
                            if len(stalls) >= 3:
                                out(f"ABORT {len(stalls)} stalls within 60 s phase={phase()}")
                    if r < 0.3 and takeoff_t is not None:
                        out(f"ABORT 1s window rtf={r:.2f} < 0.3 at {t:.0f} phase={phase()}")
                    win_first = (w, sim)
    # A6 gap in the run's resource record
    res = run_dir / "resources.csv"
    if res.exists():
        with open(res) as f:
            for row in csv.DictReader(f):
                s = row.get("stamp_s")
                if not s or s in seen_res:
                    continue
                seen_res.add(s)
                t = float(s)
                if last_res is not None and t - last_res >= 2.0:
                    out(f"ABORT A6 gap {t - last_res:.1f}s at {t:.0f} phase={phase()}")
                last_res = t if last_res is None else max(last_res, t)
    # PX4 takeoff / estimator
    px4 = run_dir / "px4_drone_nav.log"
    if px4.exists():
        with open(px4, errors="replace") as f:
            f.seek(pos["px4"])
            for line in f:
                if "Takeoff detected" in line and takeoff_t is None:
                    takeoff_t = time.time()
                    out(f"EVENT takeoff at {takeoff_t:.0f}")
                if takeoff_t is not None and ekf_re.search(line):
                    out(f"ABORT estimator: {line.strip()[:160]} phase={phase()}")
            pos["px4"] = f.tell()
    # memory pressure
    if mem_p.exists():
        with open(mem_p) as f:
            f.seek(pos["mem"])
            for line in f:
                p = line.strip().split(",")
                if len(p) < 7 or p[0] == "wall":
                    continue
                try:
                    avail, swap, full10 = float(p[2]), float(p[3]), float(p[5])
                except ValueError:
                    continue
                swap0 = swap if swap0 is None else swap0
                # Supervisor decision 2026-11-13 (1): abort only on available memory < 2.0 GB (2048 MiB)
                # or PSI memory full avg10 > 1 %; swap growth > 100 MiB is a logged warning (once).
                if avail < 2048 or full10 > 1.0:
                    out(f"ABORT memory avail={avail:.0f}MiB swap+={swap - swap0:.0f} psi_full10={full10} phase={p[1]}")
                elif swap - swap0 > 100 and not swap_warned:
                    swap_warned = True
                    out(f"WARN memory swap+={swap - swap0:.0f}MiB avail={avail:.0f}MiB psi_full10={full10} phase={p[1]}")
            pos["mem"] = f.tell()
    # foreign objectives
    if relay_p.exists():
        with open(relay_p) as f:
            f.seek(pos["relay"])
            for line in f:
                if '"foreign_objective"' in line or '"stand_down"' in line:
                    out(f"ABORT foreign objective: {line.strip()[:200]}")
            pos["relay"] = f.tell()
    time.sleep(1.0)
