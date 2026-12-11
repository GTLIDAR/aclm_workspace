#!/usr/bin/env python3
"""Headless driver + monitor for one ACLM dummy (model-rollout) scenario.

Replaces the interactive parts of the upstream launch files:
  * the gnome-terminal GaitCommandNode  -> publishes the 'trot' mode schedule
  * the RViz '2D Nav Goal'              -> publishes /move_base_simple/goal
and records the MPC observations / target trajectories to compute
  * cargo tracking error w.r.t. the published target trajectory,
  * final cargo error w.r.t. the goal,
  * formation error (robot base xy vs cargo pose + nominal offset).

Writes a JSON summary to --out.
"""
import argparse
import json
import math
import re
import sys
import time

import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped
from ocs2_msgs.msg import mode_schedule, mpc_observation, mpc_target_trajectories

ROBOT_DIM = 24
CARGO_DIM = 12


def load_offsets(task_file, n):
    txt = open(task_file).read()
    block = txt[txt.index("initialStateOffset"):]
    offs = []
    for r in range(1, n + 1):
        b = block[block.index("robot_%d" % r):]
        b = b[: b.index("}")]
        vals = {}
        for m in re.finditer(r"\((\d),0\)\s*([-\d.eE+]+)", b):
            vals[int(m.group(1))] = float(m.group(2))
        offs.append([vals.get(0, 0.0), vals.get(1, 0.0), vals.get(3, 0.0)])
    return np.array(offs)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--robots", type=int, required=True)
    ap.add_argument("--task", required=True)
    ap.add_argument("--dx", type=float, default=1.0)
    ap.add_argument("--dy", type=float, default=0.0)
    ap.add_argument("--dyaw_deg", type=float, default=0.0)
    ap.add_argument("--duration", type=float, default=7.0, help="simulated seconds to record after the goal")
    ap.add_argument("--wall_timeout", type=float, default=900.0)
    ap.add_argument("--out", required=True)
    args = ap.parse_args(rospy.myargv()[1:])

    n = args.robots
    co = n * ROBOT_DIM  # cargo state offset
    offsets = load_offsets(args.task, n)

    rospy.init_node("aclm_headless_monitor", anonymous=True)
    obs = []  # (t, cargo xyz, cargo yaw, robots xy)
    targets = []  # list of (times, cargo states)
    nan_seen = [False]

    def obs_cb(m):
        x = np.array(m.state.value, dtype=float)
        if not np.all(np.isfinite(x)):
            nan_seen[0] = True
            return
        robots = np.array([x[r * ROBOT_DIM: r * ROBOT_DIM + 2] for r in range(n)])
        obs.append((m.time, x[co:co + 3].copy(), x[co + 6], robots))

    def tgt_cb(m):
        ts = np.array(m.timeTrajectory)
        xs = np.array([np.array(s.value)[co:co + 12] for s in m.stateTrajectory])
        targets.append((ts, xs))

    rospy.Subscriber("/legged_robot_mpc_observation", mpc_observation, obs_cb, queue_size=100)
    rospy.Subscriber("/legged_robot_mpc_target", mpc_target_trajectories, tgt_cb, queue_size=10)
    gait_pub = rospy.Publisher("/legged_robot_mpc_mode_schedule", mode_schedule, queue_size=1, latch=True)
    goal_pub = rospy.Publisher("/move_base_simple/goal", PoseStamped, queue_size=1)

    print("[monitor] waiting for first MPC observation ...", flush=True)
    t0 = time.time()
    while not rospy.is_shutdown() and not obs:
        if time.time() - t0 > 600:
            print("[monitor] no observation after 600 s", flush=True)
            json.dump({"ok": False, "reason": "no observation"}, open(args.out, "w"))
            return 1
        time.sleep(0.1)
    print("[monitor] first observation after %.1f s (wall)" % (time.time() - t0), flush=True)
    time.sleep(2.0)

    # 'trot' gait from config/info/gait.info: LF_RH(9), RF_LH(6), switching times 0, 0.4, 0.8
    gm = mode_schedule()
    gm.eventTimes = [0.0, 0.4, 0.8]
    gm.modeSequence = [9, 6]
    gait_pub.publish(gm)
    print("[monitor] published gait 'trot'", flush=True)
    time.sleep(2.0)

    _, c0, yaw0, _ = obs[-1]
    goal = np.array([c0[0] + args.dx, c0[1] + args.dy])
    gyaw = yaw0 + math.radians(args.dyaw_deg)
    ps = PoseStamped()
    ps.header.frame_id = "odom"
    ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = goal[0], goal[1], c0[2]
    ps.pose.orientation.z, ps.pose.orientation.w = math.sin(gyaw / 2), math.cos(gyaw / 2)
    n_tgt_before = len(targets)
    for _ in range(20):
        ps.header.stamp = rospy.Time.now()
        goal_pub.publish(ps)
        time.sleep(0.5)
        if len(targets) > n_tgt_before:
            break
    goal_accepted = len(targets) > n_tgt_before
    t_goal = obs[-1][0]
    print("[monitor] goal (%.2f, %.2f, yaw %.1f deg) sent at t=%.2f, accepted=%s"
          % (goal[0], goal[1], math.degrees(gyaw), t_goal, goal_accepted), flush=True)

    t_end_wall = time.time() + args.wall_timeout
    while not rospy.is_shutdown() and time.time() < t_end_wall and obs[-1][0] < t_goal + args.duration:
        time.sleep(0.2)

    # ---- metrics ----
    res = {"ok": True, "robots": n, "goal": goal.tolist(), "goal_yaw_deg": math.degrees(gyaw),
           "goal_accepted": goal_accepted, "nan_state": nan_seen[0], "n_obs": len(obs)}
    sim_T = obs[-1][0] - obs[0][0]
    res["sim_time_s"] = sim_T
    res["wall_time_s"] = time.time() - t0
    res["realtime_factor"] = sim_T / max(res["wall_time_s"], 1e-6)
    # tracking error vs latest target trajectory valid at each observation time
    trk_pos, trk_yaw = [], []
    # each published target trajectory is valid from its first time stamp until the next one starts
    starts = [tg[0][0] for tg in targets]
    for (t, c, yaw, _) in obs:
        if t < t_goal:
            continue
        k = max([i for i, s0 in enumerate(starts) if s0 <= t], default=None)
        if k is None:
            continue
        ts, xs = targets[k]
        p = np.array([np.interp(t, ts, xs[:, j]) for j in range(3)])
        y = np.interp(t, ts, xs[:, 6])
        trk_pos.append(np.linalg.norm(p - c))
        trk_yaw.append(abs(math.degrees((yaw - y + math.pi) % (2 * math.pi) - math.pi)))
    res["n_targets"] = len(targets)
    if trk_pos:
        res["track_pos_rms_m"] = float(np.sqrt(np.mean(np.square(trk_pos))))
        res["track_pos_max_m"] = float(np.max(trk_pos))
        res["track_yaw_max_deg"] = float(np.max(trk_yaw))
    _, cf, yf, _ = obs[-1]
    res["final_cargo"] = cf.tolist()
    res["final_xy_err_m"] = float(np.linalg.norm(cf[:2] - goal))
    res["final_yaw_err_deg"] = abs(math.degrees((yf - gyaw + math.pi) % (2 * math.pi) - math.pi))
    res["cargo_z_range_m"] = [float(min(o[1][2] for o in obs)), float(max(o[1][2] for o in obs))]
    # formation: robot base xy vs cargo xy + R(yaw) * nominal offset
    form = []
    for (t, c, yaw, rob) in obs:
        R = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
        for r in range(n):
            form.append(np.linalg.norm(rob[r] - (c[:2] + R @ offsets[r, :2])))
    res["formation_err_max_m"] = float(np.max(form))
    res["formation_err_mean_m"] = float(np.mean(form))
    json.dump(res, open(args.out, "w"), indent=1)
    print("[monitor] " + json.dumps(res), flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
