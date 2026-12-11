#!/usr/bin/env bash
# Run ONE headless ACLM dummy (flat, non-perceptive) scenario and summarise it.
#   run_scenario.bash <two|three|four> <central|admm> [duration_s]
# Output: /tmp/aclm_out/<n>_<mode>/{launch.log,monitor.json,residuals.txt,summary.json}
set -u
N=${1:?two|three|four}; MODE=${2:?central|admm}; DUR=${3:-15}
case $N in two) NR=2;; three) NR=3;; four) NR=4;; *) echo "bad N"; exit 2;; esac
PKG=$(rospack find ocs2_multi_robot)
OUT=${ACLM_OUT:-/tmp/aclm_out}/${N}_${MODE}
rm -rf "$OUT"; mkdir -p "$OUT"
if [ "$MODE" = admm ]; then SUF=_admm; else SUF=; fi
SRC_LAUNCH=$PKG/launch/${N}_quadruped_dummy${SUF}.launch
SRC_TASK=$PKG/config/info/${N}_quadruped_w_cargo${SUF}.info

# headless copy of the upstream launch: drop the gnome-terminal gait node (gait is published by the monitor)
python3 - "$SRC_LAUNCH" "$OUT/headless.launch" <<'EOF'
import re, sys
s = open(sys.argv[1]).read()
s = re.sub(r'<node[^>]*type="GaitCommandNode".*?/>', '', s, flags=re.S)
open(sys.argv[2], 'w').write(s)
EOF
# task file copy: only turn on logging (ADMM residual history, per-cycle MPC timing print); solver settings untouched
sed -e 's|logMpcResiduals *false|logMpcResiduals               true|' \
    -e "s|debugPrint  *false|debugPrint                     true|" \
    -e "s|mpcResidualLogPath .*|mpcResidualLogPath            \"$OUT/residuals.txt\"|" \
    "$SRC_TASK" > "$OUT/$(basename "$SRC_TASK")"
TASK=$OUT/$(basename "$SRC_TASK")

export ROS_MASTER_URI=http://localhost:${ROS_PORT:-11582}
echo "[scenario] $N robots, $MODE, master $ROS_MASTER_URI, task $(basename "$SRC_TASK")"
roslaunch -p "${ROS_PORT:-11582}" "$OUT/headless.launch" rviz:=false taskFile:="$TASK" > "$OUT/launch.log" 2>&1 &
LPID=$!
python3 "$(dirname "$0")/scenario_monitor.py" --robots $NR --task "$TASK" --duration "$DUR" --out "$OUT/monitor.json"
MRC=$?
kill -INT $LPID 2>/dev/null
for i in $(seq 1 60); do kill -0 $LPID 2>/dev/null || break; sleep 1; done
kill -9 $LPID 2>/dev/null; pkill -9 -f rosmaster 2>/dev/null; sleep 1

python3 - "$OUT" "$MODE" <<'EOF'
import json, re, sys, os, numpy as np
out, mode = sys.argv[1], sys.argv[2]
log = open(os.path.join(out, 'launch.log'), errors='replace').read()
lat = [float(x) for x in re.findall(r'###\s+Latest\s*:\s*([\d.eE+-]+)\s*\[ms\]', log)]
s = json.load(open(os.path.join(out, 'monitor.json')))
if lat:
    a = np.array(lat[20:] if len(lat) > 40 else lat)  # skip warm-up solves
    s.update(mpc_solves=len(lat), mpc_ms_median=float(np.median(a)), mpc_ms_mean=float(a.mean()),
             mpc_ms_p90=float(np.percentile(a, 90)), mpc_ms_max=float(a.max()))
m = re.search(r'Cargo Subproblem\s*:\s*([\d.]+).*?Robot Subproblems\s*:\s*([\d.]+).*?Dual Update\s*:\s*([\d.]+)', log, re.S)
if m: s['admm_avg_ms'] = dict(cargo=float(m.group(1)), robots=float(m.group(2)), dual=float(m.group(3)))
m = re.search(r'computed over (\d+) total ADMM iterations', log)
if m: s['admm_total_iters'] = int(m.group(1))
rf = os.path.join(out, 'residuals.txt')
if os.path.exists(rf):
    r = np.loadtxt(rf, comments='#', ndmin=2)
    if r.size:
        p = r[:, 1]
        s.update(admm_residual_records=int(len(p)), admm_primal_res_median=float(np.median(p)),
                 admm_primal_res_max=float(p.max()), admm_frac_below_tol=float(np.mean(p <= 5e-3)))
s['errors_in_log'] = len(re.findall(r'(?im)^.*(exception|segmentation fault|has died|process has died).*$', log))
json.dump(s, open(os.path.join(out, 'summary.json'), 'w'), indent=1)
keys = ['robots','mpc_solves','mpc_ms_median','mpc_ms_mean','mpc_ms_p90','track_pos_rms_m','track_pos_max_m',
        'track_yaw_max_deg','final_xy_err_m','formation_err_max_m','admm_primal_res_median','admm_frac_below_tol',
        'nan_state','errors_in_log']
print('[scenario] SUMMARY ' + mode + ' ' + ' '.join('%s=%s' % (k, (round(s[k], 4) if isinstance(s.get(k), float) else s.get(k))) for k in keys if k in s), flush=True)
EOF
exit $MRC
