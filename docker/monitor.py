#!/usr/bin/env python3
"""Headless FUEL trial monitor.

Waits for the exploration FSM to reach WAIT_TRIGGER (read from the roslaunch log), sends the
RViz-equivalent trigger (/move_base_simple/goal), records odometry and planner traffic until the
FSM reports FINISH (no frontier left) or the timeout, then prints one [trial] summary line.
Coverage comes from the known-volume curve that map_ros.cpp appends to its hard-coded curve1.txt.
"""
import math, os, re, sys, time
import numpy as np
import rospy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped
from bspline.msg import Bspline

CURVE = "/home/boboyu/workspaces/plan_ws/src/fast_planner/exploration_manager/resource/curve1.txt"


def load_pcd(path):
    with open(path) as f:
        for line in f:
            if line.startswith("DATA"):
                break
        return np.loadtxt(f, dtype=np.float32)[:, :3]


def min_clearance(traj, cloud):
    best = np.inf
    for i in range(0, len(traj), 200):
        d = ((traj[i:i + 200, None, :] - cloud[None, :, :]) ** 2).sum(-1)
        best = min(best, float(d.min()))
    return math.sqrt(best)


def main():
    rospy.init_node("fuel_monitor", anonymous=True, disable_signals=True)
    label = rospy.get_param("~label", "trial")
    log = rospy.get_param("~launch_log")
    pcd = rospy.get_param("~pcd")
    timeout = float(rospy.get_param("~timeout", 400))
    box_vol = float(rospy.get_param("~box_volume", 20 * 30 * 2))
    traj_csv = rospy.get_param("~traj_csv", "")

    odom = []
    nbs = [0]
    rospy.Subscriber("/state_ukf/odom", Odometry, lambda m: odom.append(
        (m.header.stamp.to_sec(), m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z)))
    rospy.Subscriber("/planning/bspline", Bspline, lambda m: nbs.__setitem__(0, nbs[0] + 1))
    goal_pub = rospy.Publisher("/move_base_simple/goal", PoseStamped, queue_size=1, latch=False)

    def logtext():
        try:
            with open(log, errors="replace") as f:
                return f.read()
        except IOError:
            return ""

    t0 = time.time()
    while "to WAIT_TRIGGER" not in logtext():
        if time.time() - t0 > 120:
            print("[trial] %s FAIL: FSM never reached WAIT_TRIGGER" % label); return 1
        time.sleep(0.5)
    time.sleep(3.0)  # let the first frontiers be computed (frontierCallback, 0.5 s timer, 5 skips)

    goal = PoseStamped(); goal.header.frame_id = "world"
    goal.pose.position.z = 1.0; goal.pose.orientation.w = 1.0
    while "Triggered!" not in logtext():
        goal.header.stamp = rospy.Time.now()
        goal_pub.publish(goal)
        time.sleep(1.0)
        if time.time() - t0 > 180:
            print("[trial] %s FAIL: trigger not accepted" % label); return 1
    t_trig = rospy.Time.now().to_sec()
    print("[demo] %s triggered" % label, flush=True)

    finished = False
    last_report = time.time()
    while rospy.Time.now().to_sec() - t_trig < timeout:
        txt = logtext()
        if re.search(r"from \w+ to FINISH", txt):
            finished = True
            break
        if time.time() - last_report > 30:
            p = odom[-1] if odom else (0, 0, 0, 0)
            print("[demo] %s t=%.0fs pos=(%.1f,%.1f,%.1f) trajs=%d" % (
                label, rospy.Time.now().to_sec() - t_trig, p[1], p[2], p[3], nbs[0]), flush=True)
            last_report = time.time()
        time.sleep(0.2)
    t_end = rospy.Time.now().to_sec()
    expl_time = t_end - t_trig

    tr = np.array([o for o in odom if t_trig <= o[0] <= t_end], dtype=np.float64)
    dist = float(np.linalg.norm(np.diff(tr[:, 1:], axis=0), axis=1).sum()) if len(tr) > 1 else 0.0
    if traj_csv and len(tr):
        np.savetxt(traj_csv, tr, delimiter=",", header="t,x,y,z", fmt="%.3f")
    # subsample ~ every 5 cm of flight for the clearance check
    keep, last = [], None
    for p in tr[:, 1:]:
        if last is None or np.linalg.norm(p - last) > 0.05:
            keep.append(p); last = p
    clear = min_clearance(np.array(keep, dtype=np.float32), load_pcd(pcd)) if keep else float("nan")

    vol = float("nan")
    try:
        lines = open(CURVE).read().strip().splitlines()
        vol = float(lines[-1].split("vol:")[1])
    except Exception:
        pass
    m = re.findall(r"flight time: ([\d.]+), path length: ([\d.]+), mean vel: ([\d.]+)", logtext())
    srv = ("traj_server: flight %.1f s, path %.1f m, mean vel %.2f m/s" % tuple(map(float, m[-1]))) if m else "traj_server: -"
    tot = re.findall(r"Total time: ([\d.]+)", logtext())
    plan_ms = 1000 * np.mean([float(x) for x in tot]) if tot else float("nan")
    ok = finished and clear > 0.1 and vol / box_vol > 0.5
    print("[trial] %s %s: finished=%s time=%.1f s distance=%.1f m known_volume=%.1f m3 (%.0f%% of %g m3 box) "
          "min_clearance=%.2f m trajs=%d mean_plan=%.0f ms; %s" % (
              label, "PASS" if ok else "FAIL", finished, expl_time, dist, vol, 100 * vol / box_vol, box_vol,
              clear, nbs[0], plan_ms, srv), flush=True)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
