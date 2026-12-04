"""S3 phase director (host). Reads ONLY the relay's own log (no simulator truth) and creates the
tracker's control files:
  arm      10 s after the mission-complete acknowledgement (arming guard of vla_follow_live.py)
  dropout  for 5 s, 30 s after the drone first rests at its standoff goal
Phases are appended to the launcher's steps.log as "DIRECTOR <PHASE> ..." lines:
  ARMED -> FIRST_OBJECTIVE -> AT_STANDOFF -> DROPOUT_ON -> DROPOUT_OFF -> RESUMED|NO_RESUME -> END
"At standoff" = 3 consecutive non-hold relay objectives whose goal is within 1.0 m (horizontal) of
the drone position the relay logged with them. Timeouts end the flight normally (findings).
Usage: python3 s3_director.py <relay_jsonl> <live_dir> <steps_log>
"""
import json
import math
import sys
import time
from pathlib import Path

relay_p, live, steps = Path(sys.argv[1]), Path(sys.argv[2]), Path(sys.argv[3])
ARM_DELAY_S, HOLD_S, DROPOUT_S, RESUME_WAIT_S, TAIL_S = 10.0, 30.0, 5.0, 30.0, 20.0
FIRST_OBJ_TIMEOUT_S, STANDOFF_TIMEOUT_S = 60.0, 90.0
# S12-7: an AMBIGUOUS_SEED waits for the operator's selection with no objective; FIRST_OBJ_TIMEOUT_S (env) lets the
# flight wait for it (s12_id_c1 ended 60 s after arming while the user was choosing). Default unchanged (60 s).
import os  # noqa: E402
FIRST_OBJ_TIMEOUT_S = float(os.environ.get("FIRST_OBJ_TIMEOUT_S", FIRST_OBJ_TIMEOUT_S))


def step(s):
    with open(steps, "a") as f:
        f.write(f"{time.time():.3f} DIRECTOR {s}\n")
    print(s, flush=True)


pos = 0
recs = []


def poll():
    global pos
    if not relay_p.exists():
        return
    with open(relay_p) as f:
        f.seek(pos)
        chunk = f.read()
    complete = chunk[:chunk.rfind("\n") + 1] if "\n" in chunk else ""
    pos += len(complete)
    for line in complete.splitlines():
        try:
            recs.append(json.loads(line))
        except ValueError:
            pass


def wait_for(pred, timeout):
    t0 = time.time()
    while timeout is None or time.time() - t0 < timeout:
        if (live / "stop").exists():
            sys.exit(0)
        poll()
        r = pred()
        if r:
            return r
        time.sleep(0.2)
    return None


def sleep_s(s):
    t0 = time.time()
    while time.time() - t0 < s:
        if (live / "stop").exists():
            sys.exit(0)
        poll()
        time.sleep(0.1)


done = wait_for(lambda: next((r for r in recs if r.get("k") == "ack" and r.get("mission_completed")), None), None)
sleep_s(max(0.0, ARM_DELAY_S - (time.time() - done["wall"])))
if (live / "arm_gate_required").exists():
    # Host gate (vla_flight.sh): arm only after the launcher has judged takeoff -> mission complete.
    if not (live / "arm_gate").exists():
        step("WAITING_FOR_HOST_GATE")
    wait_for(lambda: (live / "arm_gate").exists(), None)
(live / "arm").touch()
arm_wall = time.time()
step(f"ARMED {time.time() - done['wall']:.1f} s after the mission-complete acknowledgement")


def sim_now():
    return max((r.get("sim", 0.0) for r in recs[-50:]), default=0.0) if recs else 0.0


if len(sys.argv) > 5 and sys.argv[4] == "shadow":
    # S5-shadow (2026-11-12): the relay publishes nothing; arm, then end when its sim clock passes END_SIM.
    end_sim = float(sys.argv[5])
    wait_for(lambda: sim_now() >= end_sim, None)
    step(f"END done (sim >= {end_sim:.0f})")
    sys.exit(0)


def objectives(after):
    return [r for r in recs if r.get("k") == "objective" and r.get("published") and r["wall"] >= after]


first = wait_for(lambda: next((o for o in objectives(arm_wall) if not o["hold"]), None), FIRST_OBJ_TIMEOUT_S)
if first is None:
    step(f"END no_objective_within_{FIRST_OBJ_TIMEOUT_S:.0f}s_of_arming")
    sys.exit(0)
step(f"FIRST_OBJECTIVE epoch={first['epoch']} goal={first['goal']} drone={first['drone']} {first['wall'] - arm_wall:.2f} s after arming")


def at_standoff():
    o = [x for x in objectives(first["wall"])]
    if len(o) < 3:
        return None
    last = o[-3:]
    if all((not x["hold"]) and x["drone"] and math.hypot(x["goal"][0] - x["drone"][0], x["goal"][1] - x["drone"][1]) <= 1.0
           for x in last):
        return last[-1]
    return None


st = wait_for(at_standoff, STANDOFF_TIMEOUT_S)
if st is None:
    step(f"END not_at_standoff_within_{STANDOFF_TIMEOUT_S:.0f}s")
    sys.exit(0)
step(f"AT_STANDOFF goal={st['goal']} drone={st['drone']} {st['wall'] - first['wall']:.1f} s after the first objective")
if len(sys.argv) > 5 and sys.argv[4] == "s4a":
    # S4a (moving target): no dropout; follow until the relay's sim clock passes END_SIM.
    end_sim = float(sys.argv[5])
    if len(sys.argv) > 7:  # S5c: detection dropout from sim DROP_AT for DROP_S seconds
        drop_at, drop_s = float(sys.argv[6]), float(sys.argv[7])
        wait_for(lambda: sim_now() >= drop_at, None)
        (live / "dropout").touch()
        step(f"DROPOUT_ON sim {sim_now():.2f}")
        wait_for(lambda: sim_now() >= drop_at + drop_s, None)
        (live / "dropout").unlink(missing_ok=True)
        step(f"DROPOUT_OFF sim {sim_now():.2f}")
    wait_for(lambda: sim_now() >= end_sim, None)
    step(f"END done (sim >= {end_sim:.0f})")
    sys.exit(0)
sleep_s(HOLD_S)
(live / "dropout").touch()
step("DROPOUT_ON")
sleep_s(DROPOUT_S)
(live / "dropout").unlink(missing_ok=True)
off_wall = time.time()
step("DROPOUT_OFF")
res = wait_for(lambda: next((o for o in objectives(off_wall) if not o["hold"]), None), RESUME_WAIT_S)
if res is None:
    step(f"NO_RESUME within {RESUME_WAIT_S:.0f} s of the dropout's end")
else:
    step(f"RESUMED epoch={res['epoch']} reason={res['reason']} {res['wall'] - off_wall:.2f} s after the dropout's end")
sleep_s(TAIL_S)
step("END done")
