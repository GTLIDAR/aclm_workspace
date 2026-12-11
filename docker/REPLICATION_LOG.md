---
venue: IROS
year: 2026
repo: GTLIDAR__aclm_workspace
url: https://github.com/GTLIDAR/aclm_workspace
commit: c464cf9
paper: "ACLM: ADMM-Based Distributed Model Predictive Control for Collaborative Loco-Manipulation"
languages: C++, Python
ros: ROS 1 Noetic
upstream_docker: Dockerfile works (after `git submodule update --init --recursive`; 19.5 min catkin build with 3 jobs); prebuilt image pengyuanshu/aclm:noetic-v1 also works and matches the checkout
replication_files: docker/Dockerfile.demo, docker/demo/run_demo.bash, docker/demo/run_scenario.bash, docker/demo/scenario_monitor.py
base_image: pengyuanshu/aclm:noetic-v1 (default) or osrr/gtlidar__aclm_workspace:upstream (built from upstream Dockerfile, FROM osrf/ros:noetic-desktop-full)
gpu_required: "no"
data: bundled (robot URDFs, task .info files; flat "dummy" scenarios need no terrain data)
demo: headless model-rollout runs of the upstream flat box scenarios, 2/3/4 B1-Z1 robots x centralized SQP-MPC vs ADMM-distributed MPC; trot + goal 1 m ahead; reports MPC solve time per cycle, cargo tracking/final error, formation error and ADMM consensus residual
run_command: docker pull pengyuanshu/aclm:noetic-v1 && docker build -f docker/Dockerfile.demo -t osrr/gtlidar__aclm_workspace:demo . && docker run --rm --cpus=3 --name osrr_aclm -e ROS_DOMAIN_ID=282 osrr/gtlidar__aclm_workspace:demo
result: success
result_detail: 6/6 scenarios PASS; median MPC solve central/ADMM 36.1/12.1 ms (2 robots), 116.0/20.3 ms (3), 271.2/37.9 ms (4) -> speedup 3.0x/5.7x/7.2x vs paper 3.6x/7.1x/11.4x (3-core cap, load 12-22); final cargo error 2.0-2.5 cm, ADMM residual <=5e-3 in 97.6-98.1% of solves
fixes: initialize git submodules (Docker does not fetch them); headless launch copies without RViz and gnome-terminal GaitCommandNode; trot mode schedule and goal published by a Python monitor; debugPrint/logMpcResiduals turned on in copies of the task files (logging only)
image_size: 5.93 GB (demo on prebuilt), 5.82 GB (upstream build)
build_minutes: 20 (upstream Dockerfile, 3 catkin jobs); <1 for the demo layer
work_minutes: 40
date: "2026-12-06"
---

## Summary

ACLM is an OCS2-based MPC for 2-4 Unitree B1 quadrupeds with Z1 arms carrying a box, in a
centralized form (one SQP over all robots + cargo) and in an ADMM-distributed form (one cargo
subproblem + one per robot, consensus on the handle poses, 2 ADMM x 1 SQP iterations per cycle).
Both the upstream Dockerfile (after initializing the submodules) and the upstream prebuilt Docker Hub
image work. A headless demo layer (`docker/Dockerfile.demo`) runs the six flat "dummy" box scenarios
(2/3/4 robots x centralized/ADMM) without RViz or the gnome-terminal gait window, drives them with a
trot gait and a 1 m goal, and reports per-cycle MPC solve times, tracking, formation and consensus
residual. All six scenarios run and converge to the goal; the ADMM formulation is 3.0x / 5.7x / 7.2x
faster than the centralized baseline for 2 / 3 / 4 robots (paper: 3.6x / 7.1x / 11.4x), with absolute
times about 1.5-3x slower than the paper's laptop because of the 3-core cap and a busy host.

## Repository

- `src/ocs2_multi_robot`: the method (MPC nodes `MultiRobotDummyMpcNode` = centralized,
  `MultiRobotDummyConsensusMpcNode` = ADMM; `alternating_base/ConsensusADMMSolver`), dummy MRT rollout node,
  target publisher (goal / cmd_vel / waypoints), 15 launch files (dummy and perceptive, centralized and ADMM),
  task files `config/info/*.info`.
- `src/ocs2_quadruped`: gait schedule / keyboard gait publisher.
- Submodules (not populated in the checkout): `src/ocs2` (GTLIDAR fork), `src/ocs2_robotic_assets`, `src/mapping_third_party`
  (elevation_mapping, convex_plane_decomposition, grid_map, CGAL wrapper...).
- Upstream `Dockerfile` + `compose.yaml` (ROS Noetic desktop-full, catkin build) and a prebuilt image
  `pengyuanshu/aclm:noetic-v1` (Oct 2026).
- No NN training. Paper results (arXiv 2603.07095, Fig. 3, i7-14650HX): flat terrain distributed median CPU time
  6.73-11.63 ms vs centralized 24.38-133.13 ms, speedups 3.6x/7.1x/11.4x for 2/3/4 robots; distributed runs at
  100 Hz flat (50 Hz perceptive), centralized < 30 Hz for 3-4 robots; tracking max 0.018 m / 1.64 deg with
  MPC + WBC (Fig. 5, obstacle course).

## Steps

1. Read README/package README/launch files. The checkout had empty submodule directories; ran
   `git submodule update --init --recursive` (all three are public; pinned commits checked out).
2. Pulled `pengyuanshu/aclm:noetic-v1` and copied its `/workspace/src/ocs2_multi_robot` and `ocs2_quadruped` out:
   `diff -rq` against the checkout shows them identical (image additionally contains cached `auto_generated/`
   CppADCodeGen libraries).
3. Started the upstream Dockerfile build in parallel, untouched, with `--build-arg CATKIN_JOBS=3`
   (`--parallel-packages 1`): it succeeded in 1169 s (catkin step) with only warnings -> `osrr/gtlidar__aclm_workspace:upstream`.
4. Headless driver: the launch files start RViz (switchable) and a `GaitCommandNode` inside `gnome-terminal`
   (keyboard). `run_scenario.bash` creates a copy of the upstream launch file with that node stripped, runs it
   with `rviz:=false` on its own roscore (port 11582), and `scenario_monitor.py` publishes the `trot` mode schedule
   (modes [9,6], event times [0,0.4,0.8], from `gait.info`) on `/legged_robot_mpc_mode_schedule` and a
   `/move_base_simple/goal` 1 m ahead of the cargo, then records observations / target trajectories for 7 s of
   simulated time after the goal.
5. Metrics: per-cycle solve time from OCS2's `### MPC_ROS Benchmarking ... Latest : X [ms]` print (wall time of
   each MPC run, first 20 solves dropped). `three_quadruped_w_cargo.info` has `debugPrint false` (first run had
   no timing for 3-robot centralized), so the task-file copy now sets `debugPrint true` and
   `alternating.logMpcResiduals true` (solver settings untouched). ADMM primal residual history written by the
   solver destructor on SIGINT. Fixed a monitor bug: the target publisher re-publishes the target every ~1 s, so
   tracking error is now computed against the target trajectory valid at each observation time.
6. Noted the dummy loop is synchronous with the MPC (one policy per 10 ms of simulated time), so simulated time
   runs at 0.03-0.4x real time; the monitor waits on simulated time.
7. Ran the full 6-scenario demo on the prebuilt image (PASS) and on the upstream-built image (PASS, reported below),
   plus a 2-robot re-check of the default prebuilt-based image with the final scripts (PASS).

## Result

Upstream-built image, `--cpus=3`, host load average 12.2 at start / 22.5 at end (16 threads, other
replications running):

```
[demo] robots mode     solves  median_ms  mean_ms  p90_ms  rt_factor  trk_rms_m  trk_max_m  final_err_m  form_max_m  admm_res_med  frac<=5e-3
[demo] two    central    1610      36.13    38.51   49.06      0.211     0.0013     0.0051       0.0252      0.0488             -          -
[demo] two    admm       1826      12.12    14.30   21.18      0.405     0.0049     0.0142       0.0240      0.0193      7.48e-04      0.981
[demo] three  central    1486     116.04   120.69  146.77      0.076     0.0001     0.0025       0.0235      0.0553             -          -
[demo] three  admm       1642      20.25    27.22   45.24      0.238     0.0027     0.0083       0.0199      0.0311      1.29e-03      0.981
[demo] four   central    1440     271.18   269.40  294.03      0.035     0.0001     0.0026       0.0231      0.0457             -          -
[demo] four   admm       1582      37.90    41.63   64.18      0.173     0.0017     0.0056       0.0197      0.0418      1.37e-03      0.976
[demo] speedup two: centralized 36.13 ms / ADMM 12.12 ms = 3.0x   (paper, flat, i7-14650HX: 2:3.6x 3:7.1x 4:11.4x)
[demo] speedup three: centralized 116.04 ms / ADMM 20.25 ms = 5.7x   (paper, flat, i7-14650HX: 2:3.6x 3:7.1x 4:11.4x)
[demo] speedup four: centralized 271.18 ms / ADMM 37.90 ms = 7.2x   (paper, flat, i7-14650HX: 2:3.6x 3:7.1x 4:11.4x)
[demo] RESULT: PASS
```

ADMM benchmarking (4 robots, prebuilt image run): cargo subproblem 5.1 ms, robot subproblems 26.5 ms,
dual update 0.2 ms per ADMM iteration (881 iterations).

Comparison with the paper (flat terrain):

| robots | central median (ours / paper) | ADMM median (ours / paper) | speedup (ours / paper) |
|---|---|---|---|
| 2 | 36.1 ms / 24.4 ms | 12.1 ms / ~6.7 ms | 3.0x / 3.6x |
| 3 | 116.0 ms / - | 20.3 ms / - | 5.7x / 7.1x |
| 4 | 271.2 ms / 133.1 ms | 37.9 ms / ~11.6 ms | 7.2x / 11.4x |

(The paper gives the flat medians only as ranges 6.73-11.63 ms and 24.38-133.13 ms; the endpoints are assumed to be 2 and 4 robots.)
Other runs: prebuilt image, load ~15-22: speedups 2.5x / 3.4x / 8.6x (ADMM 15.4 / 37.7 / 34.3 ms, central 38.5 / 126.5 / 295.1 ms);
first run (load ~8-20): ADMM 15.6 / 23.3 / 39.8 ms. Run-to-run spread of the ADMM medians is large (+-50 % for 3 robots)
because of the shared host and its parallel subproblem threads under the 3-core quota; the centralized numbers are more stable.

Qualitatively the paper's claims are reproduced: ADMM is faster in every case and the gap grows with team size;
only the 2-robot ADMM case reaches the 100 Hz budget (12 ms) here, centralized 3/4 robot runs are far below 30 Hz
(as in the paper). Constraint satisfaction: ADMM consensus primal residual median 0.7-1.4e-3, below the 5e-3
tolerance in 97.6-98.1 % of MPC solves (paper: "within threshold with rare violations" for 2 ADMM iterations);
formation error (robot base vs nominal cargo-relative offset) max 2-5.5 cm in both formulations; final cargo
error to the 1 m goal 2.0-2.5 cm, no NaNs, no node crashes.

## How to reproduce

```bash
git clone --recurse-submodules -b osrr-replication https://github.com/OpenSourceRoboticsRepos/GTLIDAR__aclm_workspace.git
cd GTLIDAR__aclm_workspace
git submodule update --init --recursive           # only needed for the upstream build
# (a) prebuilt base (default)
docker pull pengyuanshu/aclm:noetic-v1
docker build -f docker/Dockerfile.demo -t osrr/gtlidar__aclm_workspace:demo .
docker run --rm --cpus=3 --name osrr_aclm -e ROS_DOMAIN_ID=282 osrr/gtlidar__aclm_workspace:demo
# (b) from the upstream Dockerfile
docker build --progress=plain --build-arg CATKIN_JOBS=3 -t osrr/gtlidar__aclm_workspace:upstream .
docker build -f docker/Dockerfile.demo --build-arg BASE=osrr/gtlidar__aclm_workspace:upstream -t osrr/gtlidar__aclm_workspace:demo .
# subset / outputs: -e ROBOTS="two" -e MODES="admm" -e SIM_AFTER_GOAL=10 -v <dir writable by uid 1000>:/tmp/aclm_out
```

Total run time of the full demo: ~8 min on 3 cores (4-robot centralized dominates, 0.035x real time).
Per-scenario outputs: `<n>_<mode>/{launch.log,summary.json,residuals.txt}`.

## Limitations / notes

- CPU-only, `--cpus=3` quota on a busy host (load average 12-24 on 16 threads); the paper used an i7-14650HX
  laptop. The SQP uses `nThreads 4` and ADMM solves subproblems in parallel, so the 3-core cap hits ADMM with
  3-4 robots (4-5 parallel subproblems) hardest, which likely explains the lower 3/4-robot speedups. Times are
  wall-clock per MPC cycle (OCS2 MPC_ROS timer), the paper reports CPU time.
- Only the flat (non-perceptive "dummy") scenarios were benchmarked; the perceptive Gap-Slope scenarios
  (elevation mapping + plane decomposition from PLY) and the table/stretcher payloads were not run.
- Tracking numbers are against the reference trajectory generated by the target publisher in pure model rollout
  (no WBC, no model mismatch) and are not comparable with the paper's 0.018 m / 1.64 deg MPC+WBC result; the
  robustness study (mass/inertia variation) and ADMM iteration sweeps were not reproduced.
- The gait is published directly as an `ocs2_msgs/mode_schedule` (same message the keyboard node sends).
- Submodules had to be initialized in the repository folder (untracked content only, no tracked files modified).
