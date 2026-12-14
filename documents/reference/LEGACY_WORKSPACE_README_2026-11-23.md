> **Deployment status:** Windows/WSL setup has not yet been validated. The commands below describe the original research workspace and may rely on external PX4/Gazebo assets and local paths. Review [the deployment and open-source readiness audit](documents/reference/DEPLOYMENT_AND_OPEN_SOURCE_AUDIT.md) before installing dependencies or running anything. Do not use a flight launcher as a setup or smoke-test command.
# vla_perception: work directory of the VLA follow work

Untracked by the drone repository (`~/VLA/reference/px4-ros2-drone-nav`); this folder has its own local git
repository (no remote) that tracks only the code and the documents. Rearranged into the sections below on
2026-11-23; nothing was deleted (every move: [documents/reference/MOVE_MANIFEST.tsv](documents/reference/MOVE_MANIFEST.tsv);
full copy of the folder before the change: `~/VLA/scratch/.vla_perception_pre_reorg_20261123/`).

## Layout

```
vla_perception/
├── README.md             this file
├── .gitignore            what git keeps out (below)
├── code/                 every script                                          [tracked]
│   ├── vla_flight.sh       the test-world flight launcher (run from code/)
│   ├── vla_detect_live.py, vla_follow_live.py, vla_track.py, vlm_brain.py, vlm_lib.py, s3_director.py,
│   │   s3_monitor.py, abort_watchdog_v9.py, ladder_watchdog.py, host_gate.py, rtf_logger.py, ...
│   ├── gui_attach.sh, rviz_attach.sh, sim_container.sh, view1_window.py, vla_viewer.py
│   ├── s*_analyze.py, gt_score.py, ... analysis of a run folder
│   ├── make_runs_index.py  links the reports to the run folders (documents/reports/RUNS_INDEX.md)
│   ├── sessions/s11, sessions/s12/...  per-session scripts (flight wrappers run_flights.sh / fly_*.sh, replays, models)
│   ├── archive/            earlier versions kept for the record (*.pre_*, *.s12_*, *.attempt*, ...)
│   ├── patches/            diffs of the repo commits and of experiments
│   └── env/                venv requirements (req_detector_cu126.txt, req_vlm_cu126.txt, cpu_venv_freeze.txt)
├── documents/
│   ├── reference/            LLM reference documents                          [tracked]
│   │   ├── STATE.md          live state: approvals, gates, environment, verified facts
│   │   ├── INSTALL_LOG.md    venv / model install record
│   │   ├── MOVE_MANIFEST.tsv old path -> new path of the 2026-11-23 rearrangement
│   │   ├── handoffs/         HANDOFF_S12.md (current), HANDOFF_S6.md, HANDOFF_S3.md, SUPERVISOR_HANDOFF_S10.md
│   │   └── history/          dated snapshots of STATE.md and the handoffs (*.pre_<session>.md)
│   ├── briefs/             the owner's session briefs (S11 ... S12-24_CP2)      [tracked]
│   ├── reports/            session reports s2 ... s12_23, design notes            [tracked]
│   │   ├── RUNS_INDEX.md     which run folder each report cites, and the reverse
│   │   └── sessions/         report parts written inside the session folders (s11/, s12/...)
│   └── (anything else)     other documents                                       [ignored]
├── logs/                                                                         [ignored]
│   ├── runs/<label>/       one folder per flight / run: steps.log, gz_stats.csv, watchdog.log, monitor.log,
│   │                       host_gate.txt, host_mem.csv, run_dir (-> repo log/runs/<id>), restart_*.sh, ...
│   ├── launcher/           <label>.launcher.out (launcher stdout), <label>.run.out (run_flights.sh stdout)
│   ├── analysis/           analysis outputs at the old top level (<label>_analysis.txt, *_vertical.txt, scans, json)
│   ├── sessions/s11, s12/  outputs of the session scripts (same sub-paths as code/sessions/)
│   └── install/            install_detector.log, install_vlm.log
├── images/                 captured / generated images (frames, crops, contact sheets)              [ignored]
│   └── sessions/s12/...    session images (reid/crops/..., same sub-paths as code/sessions/)
└── data/                   assets                                                                   [ignored]
    ├── weights/            stock YOLO-World weights, CLIP (the fine-tune is ~/Downloads/model_weights/full_finetune.pt)
    ├── vlm_data/           VLM bench samples and outputs
    ├── worlds/, fuel_download/   world / model sources
    └── world_backups/      earlier world SDF and truth files
```

The flight **recordings** are not here: `<repo>/test_worlds/vla_follow/recordings/<label>/`. The CP2 recordings, the
repo run logs and the ulogs were archived to the CP2 snapshot on the external disk (`~/VLA/checkpoint_2/PROGRESS.md`);
the snapshot's copy of this folder (`snapshot_cp2/scratch_vla_perception/`) has the **old** layout.

## What git tracks

`code/`, `documents/reference/`, `documents/briefs/`, `documents/reports/`, this README and `.gitignore`. Ignored:
`logs/`, `images/`, `data/`, any other folder under `documents/`, image and numpy files anywhere, Python caches.
Check with `git status --ignored` or `git check-ignore -v <path>`. There is no commit yet.

## Running

Everything runs from `code/` (the scripts call each other relative to it):

```bash
cd ~/VLA/scratch/vla_perception/code
# one test-world flight (modes: NAV=lidar|stereo_tof, GAZE=0|1, SCRIPT=gaze|s3b|live, RELAY_MODE=live|shadow,
# BRAIN_CMD="...", LADDER=1, GUI=1, RVIZ=1, VIEW=1; header of vla_flight.sh)
FLIGHT_S=240 ./vla_flight.sh <label> > ../logs/launcher/<label>.launcher.out 2>&1
# the frozen final configuration with its pre-flight checks (see ~/VLA/checkpoint_2/04_RUNBOOK.md)
timeout 3600 bash sessions/s12/s12_22/run_flights.sh "<label>|vla_follow_lit_01_e7r3.sdf|targets_truth_e7r3.json|vla_follow_lit_01_s5shadow_scenario.json|s4a 235" 2>&1 | tee ../logs/launcher/<label>.run.out
# analysis of a flight
python3 s5_analyze.py <label> > ../logs/runs/<label>/analyze.txt
```

A flight writes `logs/runs/<label>/` (launcher, watchdog, monitor and gate files), the repo's
`test_worlds/vla_follow/recordings/<label>/` and `log/runs/<id>/`. A label can be used once.

## Where new things go

| new thing | goes to |
|---|---|
| a script | `code/` (a session's one-off script: `code/sessions/<session>/`); keep an old version as `code/archive/<name>.<tag>.py` |
| a run / flight | `logs/runs/<label>/` (the launcher creates it) and `logs/launcher/<label>.launcher.out` |
| an analysis output | next to its run (`logs/runs/<label>/`) or `logs/sessions/<session>/` |
| an image | `images/` |
| a brief from the owner | `documents/briefs/` |
| a report | `documents/reports/`, then `python3 code/make_runs_index.py` to link it to its runs |
| STATE / handoff | `documents/reference/` (`handoffs/`); a snapshot before a change goes to `documents/reference/history/` |
| weights, datasets, world sources | `data/` |

## Verification of the 2026-11-23 rearrangement

- Static: all 410 Python / shell files compile (`py_compile`, `bash -n`); every absolute path in the code that points
  into this folder resolves; no reference to the old layout is left in the code; `gt_score.py`'s mesh root (one level
  deeper now) resolves to the repo's `test_worlds/vla_follow/models`.
- `vla_flight.sh` with `/code` and `/logs/runs` removed is byte-identical to its CP2 version: only paths changed.
- Flights, one per launcher mode, and the repo's own urban headless simulation (2026-11-23, repo HEAD a561f3e9, tree
  clean; journal `logs/analysis/reorg_verification_flights.txt`, run folders `logs/runs/reorg_*`, analysis outputs
  `logs/runs/reorg_*/post_*.txt`):

| run | mode | result |
|---|---|---|
| reorg_gaze | default (lidar, SCRIPT=gaze) | script ran to `done`, clean exit; `gaze_analyze.py` ok |
| reorg_s3b | SCRIPT=s3b | clean exit; `s3b_analyze.py` ok |
| reorg_shadow | SCRIPT=live, RELAY_MODE=shadow | clean exit; detector 1091 frames, tracker 889 accepted, 72 shadow objectives; the director ends `no_objective_within_60s` by design in shadow mode (nothing is published) |
| reorg_final | frozen S12-23 configuration through `sessions/s12/s12_23/run_flights.sh` (live, brain, gap-fill, GAZE=1, GUI=1, RVIZ=1) | all pre-flight checks OK (tree, HEAD, fingerprint, updated hashes); first objective 0.59 s after arming, `END done (sim >= 235)`; s5_analyze, p0_lines, vertical_lines, fin_post, hb_dist, t4_extra, stall_power, s9_vertical and `sessions/s12/s12_14/m3/analyse.sh` ran |
| reorg_ladder | LADDER=1 with the relay's default arguments | monitor abort (wrong target), as `s12_lad_hide_b` without `--box e7`: a test-setup error of the verifier, not of the layout |
| reorg_ladder_b | LADDER=1 + RELAY_EXTRA, SEED_AMBIG=1 (launcher default since S12-7) | ladder watchdog killed the brain at sim 150, restarted it via `restart_brain.sh`, re-armed in 2.6 s; no objective (seed-ambiguity found no candidate: a combination never flown before) |
| reorg_ladder_c | as `s12_lad_vlm` (SEED_AMBIG=0) | first objective 0.48 s after arming; brain killed at 150, restarted, re-armed 2.6 s; `END done (sim >= 235)`; s5_analyze ok |
| reorg_stereo | NAV=stereo_tof | abort on the repo's GOAL_UNREACHABLE `unreliable_light` 9 s after takeoff, the same as `g1` (`documents/reports/g1.md`): stereo sees nothing to match in the open test world |
| repo urban headless | `./scripts/sim_urban_point_to_point_headless.sh` | every check OK, mission complete |

  Not path-related limits found on the way: `sink_scan_s12_7.py` always includes three archived flights (their repo run
  folders are in the CP2 snapshot; on `reorg_final` alone it runs); `v3_peaks.py` in `analyse.sh` looks for ulogs of
  2026-11-20 only; `s3_analyze.py` reads `relay_live.jsonl`, so it does not apply to shadow flights.
