#!/usr/bin/env bash
# ACLM headless benchmark: centralized vs ADMM-distributed MPC, 2/3/4 B1-Z1 robots carrying a box,
# flat terrain (upstream *_dummy*.launch scenarios, model-rollout simulation, no RViz / no gait terminal).
# For each scenario: trot gait + goal 1 m ahead of the cargo, record SIM_AFTER_GOAL simulated seconds.
#   env: ROBOTS="two three four"  MODES="central admm"  SIM_AFTER_GOAL=7  ROS_PORT=11582
set -u
DIR=$(cd "$(dirname "$0")" && pwd)
ROBOTS=${ROBOTS:-"two three four"}; MODES=${MODES:-"central admm"}; SIM=${SIM_AFTER_GOAL:-7}
OUTROOT=${ACLM_OUT:-/tmp/aclm_out}
echo "[demo] nproc=$(nproc)  $(uptime)"
for n in $ROBOTS; do for m in $MODES; do
  echo "[demo] ===== $n robots / $m ====="
  bash "$DIR/run_scenario.bash" "$n" "$m" "$SIM" 2>&1 | grep -E '^\[(scenario|monitor)\]' | grep -v '\[monitor\] {'
done; done

python3 - "$OUTROOT" "$ROBOTS" "$MODES" <<'EOF'
import json, os, sys
root, robots, modes = sys.argv[1], sys.argv[2].split(), sys.argv[3].split()
rows, ok = {}, True
print("\n[demo] robots mode     solves  median_ms  mean_ms  p90_ms  rt_factor  trk_rms_m  trk_max_m  final_err_m  form_max_m  admm_res_med  frac<=5e-3")
for n in robots:
    for m in modes:
        f = os.path.join(root, f"{n}_{m}", "summary.json")
        if not os.path.exists(f):
            print(f"[demo] {n:6s} {m:8s} MISSING"); ok = False; continue
        s = json.load(open(f)); rows[(n, m)] = s
        g = lambda k, fmt="%.4f": (fmt % s[k]) if isinstance(s.get(k), (int, float)) else "-"
        print(f"[demo] {n:6s} {m:8s} {g('mpc_solves','%d'):>6s} {g('mpc_ms_median','%.2f'):>10s} {g('mpc_ms_mean','%.2f'):>8s} "
              f"{g('mpc_ms_p90','%.2f'):>7s} {g('realtime_factor','%.3f'):>10s} {g('track_pos_rms_m'):>10s} {g('track_pos_max_m'):>10s} "
              f"{g('final_xy_err_m'):>12s} {g('formation_err_max_m'):>11s} {g('admm_primal_res_median','%.2e'):>13s} {g('admm_frac_below_tol','%.3f'):>10s}")
        good = (s.get("ok") and s.get("goal_accepted") and not s.get("nan_state") and "mpc_ms_median" in s
                and s.get("final_xy_err_m", 9) < 0.15)
        if not good:
            ok = False; print(f"[demo]   -> {n}/{m} FAILED checks (goal accepted, no NaN, timing parsed, final cargo error < 0.15 m)")
for n in robots:
    if all((n, k) in rows and "mpc_ms_median" in rows[(n, k)] for k in ("central", "admm")):
        c, a = rows[(n, "central")]["mpc_ms_median"], rows[(n, "admm")]["mpc_ms_median"]
        print(f"[demo] speedup {n}: centralized {c:.2f} ms / ADMM {a:.2f} ms = {c/a:.1f}x   (paper, flat, i7-14650HX: 2:3.6x 3:7.1x 4:11.4x)")
print("[demo] RESULT: " + ("PASS" if ok else "FAIL"))
EOF
