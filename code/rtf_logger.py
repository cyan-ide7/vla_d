"""Host gz world-statistics logger (flight E): every /world/<w>/stats message -> CSV
(wall receive time, sim time, real time, gz-reported RTF, iterations, paused). The publish rate of
this topic sets the RTF resolution; the analysis also derives RTF from sim/real deltas.
Run: GZ_PARTITION=<host>:ubuntu GZ_IP=127.0.0.1 python3 -I rtf_logger.py <out_csv> <seconds> [stop_file]
"""
import os, sys, time
sys.path.append("/usr/lib/python3/dist-packages")
from gz.msgs10.world_stats_pb2 import WorldStatistics
from gz.transport13 import Node
out, seconds = sys.argv[1], float(sys.argv[2])
stop = sys.argv[3] if len(sys.argv) > 3 else None
f = open(out, "w", buffering=1)
f.write("wall,sim_s,real_s,rtf,iterations,paused\n")
def cb(m):
    f.write(f"{time.time():.4f},{m.sim_time.sec + m.sim_time.nsec * 1e-9:.4f},{m.real_time.sec + m.real_time.nsec * 1e-9:.4f},"
            f"{m.real_time_factor:.4f},{m.iterations},{int(m.paused)}\n")
n = Node()
topic = f"/world/{os.environ.get('VLA_WORLD', 'vla_follow_lit_01')}/stats"
assert n.subscribe(WorldStatistics, topic, cb), topic
t_end = time.monotonic() + seconds
while time.monotonic() < t_end and not (stop and os.path.exists(stop)):
    time.sleep(0.5)
f.close()
