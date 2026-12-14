"""Host gate for test-world flights (owner's step 0, 2026-11-12). Reads only; changes no system or
power setting.

  python3 host_gate.py pre <out_txt>
      Pre-flight report (never refuses on power: desktops have no battery / adapter entry, and a laptop may fly on
      battery): the power supplies under ${VLA_POWER_SUPPLY_DIR:-/sys/class/power_supply} are logged only.
      Reports governor, platform profile, energy-performance preference and the per-core
      frequencies idle and under a short load (4 s, one busy process per 2 logical CPUs).
  python3 host_gate.py rate <gz_stats_csv> <wall_from> <wall_to> [<min_rate>=0.96] [<block_s>=15]
      Sim-time rate (gz sim time / gz real time) in consecutive 15 s blocks from <wall_from>
      (takeoff) to <wall_to> (mission complete). A trailing block shorter than 15 s is reported
      and judged too if it is at least 5 s long. Exit 1 if any judged block is under <min_rate>.
"""
import csv
import glob
import multiprocessing
import os
import sys
import time


def rd(p, default="?"):
    try:
        with open(p) as f:
            return f.read().strip()
    except OSError:
        return default


def freqs_mhz():
    out = []
    for p in sorted(glob.glob("/sys/devices/system/cpu/cpu[0-9]*/cpufreq/scaling_cur_freq"),
                    key=lambda s: int(s.split("/cpu")[2].split("/")[0])):
        out.append(int(rd(p, "0")) / 1000.0)
    return out


def summary(v):
    if not v:
        return "unavailable (n=0)"
    s = sorted(v)
    return f"min {s[0]:.0f} p50 {s[len(s) // 2]:.0f} max {s[-1]:.0f} MHz (n={len(s)})"


def _busy(t_end):
    x = 0
    while time.time() < t_end:
        x += 1


def pre(out_txt):
    lines = []
    psd = os.environ.get("VLA_POWER_SUPPLY_DIR", "/sys/class/power_supply")
    mains = [d for d in glob.glob(psd + "/*") if rd(d + "/type") == "Mains"]
    ac = {os.path.basename(d): rd(d + "/online") for d in mains}
    lines.append(f"ac_adapter {' '.join(f'{k}.online={v}' for k, v in ac.items()) or 'none found'}")
    for d in glob.glob(psd + "/BAT*"):
        lines.append(f"battery {os.path.basename(d)} status={rd(d + '/status')} capacity={rd(d + '/capacity')}%")
    govs = sorted({rd(p) for p in glob.glob("/sys/devices/system/cpu/cpu[0-9]*/cpufreq/scaling_governor")})
    epp = sorted({rd(p) for p in glob.glob("/sys/devices/system/cpu/cpu[0-9]*/cpufreq/energy_performance_preference")})
    lines.append(f"governor {','.join(govs)}  epp {','.join(epp) or '-'}  "
                 f"platform_profile {rd('/sys/firmware/acpi/platform_profile')}  "
                 f"driver {rd('/sys/devices/system/cpu/cpu0/cpufreq/scaling_driver')}  "
                 f"hw_max {int(rd('/sys/devices/system/cpu/cpu0/cpufreq/cpuinfo_max_freq', '0')) / 1000:.0f} MHz")
    lines.append(f"freq_idle  {summary(freqs_mhz())}")
    n = max(1, os.cpu_count() // 2)
    t_end = time.time() + 4.0
    procs = [multiprocessing.Process(target=_busy, args=(t_end,)) for _ in range(n)]
    for p in procs:
        p.start()
    time.sleep(3.0)
    loaded = freqs_mhz()
    for p in procs:
        p.join()
    lines.append(f"freq_load  {summary(loaded)}  ({n} busy processes, sampled at 3 s)")
    lines.append(f"freq_load_per_core {' '.join(f'{f:.0f}' for f in loaded)}")
    lines.append("HOST_GATE_PRE PASS (power supply logged, not checked)")
    text = "\n".join(lines)
    with open(out_txt, "a") as f:
        f.write(text + "\n")
    print(text)
    return 0


def rate(csv_p, w0, w1, min_rate=0.96, block_s=15.0):
    rows = []
    with open(csv_p) as f:
        for r in csv.DictReader(f):
            try:
                rows.append((float(r["wall"]), float(r["sim_s"]), float(r["real_s"])))
            except (KeyError, ValueError):
                pass
    rows = [r for r in rows if w0 <= r[0] <= w1]
    if len(rows) < 2:
        print(f"HOST_GATE_RATE FAIL no gz stats between {w0:.1f} and {w1:.1f}")
        return 1
    bad, out, start = [], [], rows[0]
    i = 0
    while True:
        j = i
        while j + 1 < len(rows) and rows[j + 1][2] - start[2] <= block_s:
            j += 1
        end = rows[j]
        dreal = end[2] - start[2]
        last = j + 1 >= len(rows)
        if dreal <= 0:
            break
        r = (end[1] - start[1]) / dreal
        judged = dreal >= 5.0
        out.append(f"{r:.3f}" + ("" if dreal >= block_s - 0.5 else f"(partial {dreal:.1f}s{'' if judged else ', not judged'})"))
        if judged and r < min_rate:
            bad.append(len(out))
        if last:
            break
        i, start = j, rows[j]
    verdict = "PASS" if not bad else f"FAIL blocks {bad} under {min_rate}"
    print(f"HOST_GATE_RATE {verdict} blocks_from_takeoff [{' '.join(out)}] span {rows[-1][2] - rows[0][2]:.1f} s")
    return 0 if not bad else 1


if __name__ == "__main__":
    if sys.argv[1] == "pre":
        sys.exit(pre(sys.argv[2]))
    a = sys.argv[2:]
    sys.exit(rate(a[0], float(a[1]), float(a[2]), *(float(x) for x in a[3:5])))
