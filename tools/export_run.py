#!/usr/bin/env python3
"""
export_run.py - turns one robot run (a folder under robot/logs/) into CSV files and a picture.

    python3 tools/export_run.py robot/logs/2026-12-13_19-20-05
    python3 tools/export_run.py robot/logs/latest

Reads   <run>/bag/*.mcap   (ROS data recorded by robot.launch.py, settings: record)
        <run>/gyro.csv     (gyro + wheel encoders, written by gopigo_udp.py)
Writes  <run>/export/
        odom.csv        wheel odometry + gyro heading as ROS sees it (odom frame)
        slam_pose.csv   where SLAM puts the robot on the map (map frame)
        map_odom.csv    SLAM's correction on top of the odometry; it should change smoothly
        jumps.csv       moments the correction jumped (> 0.2 m or > 5 degrees in one step)
        scans.csv       every lidar scan: time, first angle, angle step, then the distances in metres
        battery.csv     battery voltage
        summary.txt     the main numbers of the run
        run.png         map + both paths, heading over time, SLAM correction over time (needs matplotlib)

Works on the PC (Windows/Mac/Linux) and on the Pi:   pip install mcap mcap-ros2-support numpy matplotlib
All times are seconds since 1970 (same clock as gyro.csv), so the files line up with each other.
"""
import csv
import glob
import math
import os
import sys

JUMP_M = 0.2
JUMP_DEG = 5.0


def yaw_of(q):
    return 2.0 * math.atan2(q.z, q.w)


def compose(a, b):
    """Pose b (x, y, th) given in frame a -> the same pose in a's parent frame."""
    ax, ay, ath = a
    bx, by, bth = b
    c, s = math.cos(ath), math.sin(ath)
    return ax + c * bx - s * by, ay + s * bx + c * by, ath + bth


def wrap_deg(d):
    return (d + 180.0) % 360.0 - 180.0


def read_bag(run):
    from mcap_ros2.reader import read_ros2_messages
    files = sorted(glob.glob(os.path.join(run, "bag", "*.mcap")))
    if not files:
        sys.exit("No recording in %s/bag (is record.enabled true in settings.yaml?)" % run)
    d = {"odom": [], "map_odom": [], "slam": [], "scans": [], "battery": [], "map": None}
    m2o = None
    for path in files:
        try:
            msgs = read_ros2_messages(path)
            for m in msgs:
                t = m.log_time_ns * 1e-9
                topic, msg = m.channel.topic, m.ros_msg
                if topic == "/odom":
                    p, tw = msg.pose.pose, msg.twist.twist
                    d["odom"].append((t, p.position.x, p.position.y, yaw_of(p.orientation),
                                      tw.linear.x, tw.angular.z))
                elif topic == "/tf":
                    for tr in msg.transforms:
                        pose = (tr.transform.translation.x, tr.transform.translation.y,
                                yaw_of(tr.transform.rotation))
                        parent, child = tr.header.frame_id.lstrip("/"), tr.child_frame_id.lstrip("/")
                        if parent == "map" and child == "odom":
                            if m2o != pose:
                                d["map_odom"].append((t,) + pose)
                            m2o = pose
                        elif parent == "odom" and child == "base_link" and m2o is not None:
                            d["slam"].append((t,) + compose(m2o, pose))
                elif topic == "/scan":
                    d["scans"].append((t, msg.angle_min, msg.angle_increment, list(msg.ranges),
                                       msg.range_min, msg.range_max))
                elif topic == "/battery_voltage":
                    d["battery"].append((t, msg.data))
                elif topic == "/map":
                    i = msg.info
                    d["map"] = (list(msg.data), i.width, i.height, i.resolution,
                                i.origin.position.x, i.origin.position.y)
        except Exception as e:                  # a run cut by a power loss leaves the last file unfinished
            print("Note: %s ended early (%s) - using what could be read" % (os.path.basename(path), e))
    return d


def find_jumps(map_odom):
    jumps = []
    for a, b in zip(map_odom, map_odom[1:]):
        dist = math.hypot(b[1] - a[1], b[2] - a[2])
        dth = wrap_deg(math.degrees(b[3] - a[3]))
        if dist > JUMP_M or abs(dth) > JUMP_DEG:
            jumps.append((b[0], dist, dth, b[1], b[2], math.degrees(b[3])))
    return jumps


def write_csv(path, header, rows):
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(header)
        w.writerows(rows)


def unwrap(deg_list):
    out, off, prev = [], 0.0, None
    for d in deg_list:
        if prev is not None:
            step = d - prev
            if step > 180:
                off -= 360
            elif step < -180:
                off += 360
        out.append(d + off)
        prev = d
    return out


def read_gyro(run):
    path = os.path.join(run, "gyro.csv")
    if not os.path.exists(path):
        return []
    rows = []
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            if r.get("yaw_deg"):
                try:
                    rows.append((float(r["t"]), float(r["yaw_deg"]), r["still"] == "1"))
                except ValueError:
                    pass                        # last line cut short by a power loss
    return rows


def plot(run, out, d, jumps, gyro):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        import numpy as np
    except ImportError:
        print("matplotlib not installed - no run.png (pip install matplotlib)")
        return
    fig, ax = plt.subplots(3, 1, figsize=(10, 16), gridspec_kw={"height_ratios": [3, 1.3, 1.3]})
    a = ax[0]
    if d["map"]:
        data, w, h, res, ox, oy = d["map"]
        g = np.array(data, dtype=np.int16).reshape(h, w)
        img = np.full(g.shape, 0.85)
        img[g == 0] = 1.0
        img[g > 50] = 0.15
        a.imshow(img, cmap="gray", vmin=0, vmax=1, origin="lower",
                 extent=(ox, ox + w * res, oy, oy + h * res))
    if d["slam"]:
        s = np.array(d["slam"])
        a.plot(s[:, 1], s[:, 2], color="tab:blue", lw=1.5, label="SLAM (map)")
    if d["odom"] and d["map_odom"]:
        first = d["map_odom"][0][1:]            # odometry alone, started where SLAM started it
        o = np.array([compose(first, r[1:4]) for r in d["odom"]])
        a.plot(o[:, 0], o[:, 1], color="tab:orange", lw=1, ls="--", label="odometry only")
    for j in jumps:
        p = min(d["slam"], key=lambda r: abs(r[0] - j[0])) if d["slam"] else None
        if p:
            a.plot(p[1], p[2], "rx", ms=10, mew=2)
    a.set_aspect("equal")
    a.set_title("Map and paths (red x = SLAM correction jumped)")
    a.legend(loc="best")
    t0 = min(r[0] for r in (d["odom"] or d["slam"] or [(0,)]))
    b = ax[1]
    if gyro:
        b.plot([r[0] - t0 for r in gyro], [r[1] for r in gyro], color="tab:green", lw=1, label="gyro (bridge)")
    if d["slam"]:
        b.plot([r[0] - t0 for r in d["slam"]], unwrap([math.degrees(r[3]) for r in d["slam"]]),
               color="tab:blue", lw=1, label="SLAM")
    b.set_ylabel("heading (deg)")
    b.legend(loc="best")
    c = ax[2]
    if d["map_odom"]:
        mo = list(d["map_odom"])
        t_end = max(r[0] for r in (d["odom"] or d["slam"] or mo))
        if t_end > mo[-1][0]:
            mo.append((t_end,) + mo[-1][1:])   # the correction holds until the next change: draw it as steps
        x0, y0, th0 = mo[0][1:]
        c.plot([r[0] - t0 for r in mo], [math.hypot(r[1] - x0, r[2] - y0) for r in mo],
               color="tab:purple", drawstyle="steps-post", label="position (m)")
        c2 = c.twinx()
        c2.plot([r[0] - t0 for r in mo], unwrap([wrap_deg(math.degrees(r[3] - th0)) for r in mo]),
                color="tab:red", lw=1, drawstyle="steps-post", label="heading (deg)")
        c2.set_ylabel("heading correction (deg)", color="tab:red")
    for j in jumps:
        c.axvline(j[0] - t0, color="red", lw=0.8, ls=":")
    c.set_ylabel("SLAM correction (m)", color="tab:purple")
    c.set_xlabel("seconds from start")
    fig.tight_layout()
    fig.savefig(os.path.join(out, "run.png"), dpi=110)
    print("Picture: %s" % os.path.join(out, "run.png"))


def main():
    run = sys.argv[1] if len(sys.argv) > 1 else os.path.join("robot", "logs", "latest")
    run = os.path.realpath(run)
    out = os.path.join(run, "export")
    os.makedirs(out, exist_ok=True)
    d = read_bag(run)
    gyro = read_gyro(run)
    jumps = find_jumps(d["map_odom"])

    deg = math.degrees
    write_csv(os.path.join(out, "odom.csv"), ["t", "x_m", "y_m", "heading_deg", "v_mps", "w_dps"],
              [(f"{t:.3f}", f"{x:.4f}", f"{y:.4f}", f"{deg(th):.2f}", f"{v:.3f}", f"{deg(w):.2f}")
               for t, x, y, th, v, w in d["odom"]])
    write_csv(os.path.join(out, "slam_pose.csv"), ["t", "x_m", "y_m", "heading_deg"],
              [(f"{t:.3f}", f"{x:.4f}", f"{y:.4f}", f"{wrap_deg(deg(th)):.2f}") for t, x, y, th in d["slam"]])
    write_csv(os.path.join(out, "map_odom.csv"), ["t", "x_m", "y_m", "heading_deg"],
              [(f"{t:.3f}", f"{x:.4f}", f"{y:.4f}", f"{wrap_deg(deg(th)):.2f}") for t, x, y, th in d["map_odom"]])
    write_csv(os.path.join(out, "jumps.csv"), ["t", "jump_m", "jump_deg", "x_m", "y_m", "heading_deg"],
              [(f"{t:.3f}", f"{m:.3f}", f"{a:.2f}", f"{x:.3f}", f"{y:.3f}", f"{h:.2f}")
               for t, m, a, x, y, h in jumps])
    with open(os.path.join(out, "scans.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "angle_min_deg", "angle_step_deg", "count", "distances_m ..."])
        for t, amin, inc, ranges, rmin, rmax in d["scans"]:
            w.writerow([f"{t:.3f}", f"{deg(amin):.3f}", f"{deg(inc):.4f}", len(ranges)]
                       + [f"{r:.3f}" if rmin <= r <= rmax else "" for r in ranges])
    write_csv(os.path.join(out, "battery.csv"), ["t", "volt"], [(f"{t:.3f}", f"{v:.2f}") for t, v in d["battery"]])

    lines = []
    if d["odom"]:
        o = d["odom"]
        dist = sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(o, o[1:]))
        lines.append("Run length: %.0f s, odometry distance %.1f m" % (o[-1][0] - o[0][0], dist))
    lines.append("Messages: odom %d, SLAM poses %d, scans %d, SLAM corrections %d"
                 % (len(d["odom"]), len(d["slam"]), len(d["scans"]), len(d["map_odom"])))
    if d["map_odom"]:
        a, b = d["map_odom"][0], d["map_odom"][-1]
        lines.append("SLAM correction start -> end: %.2f m, %.1f deg"
                     % (math.hypot(b[1] - a[1], b[2] - a[2]), wrap_deg(deg(b[3] - a[3]))))
    lines.append("Jumps (> %.1f m or > %.0f deg in one step): %d" % (JUMP_M, JUMP_DEG, len(jumps)))
    for t, m, a, x, y, h in jumps[:20]:
        rel = t - (d["odom"][0][0] if d["odom"] else t)
        lines.append("  at %6.1f s: %.2f m, %+.1f deg" % (rel, m, a))
    if gyro:
        still = [r for r in gyro if r[2]]
        lines.append("Gyro rows %d (standing still %d)" % (len(gyro), len(still)))
    if d["battery"]:
        lines.append("Battery %.2f V -> %.2f V" % (d["battery"][0][1], d["battery"][-1][1]))
    with open(os.path.join(out, "summary.txt"), "w") as f:
        f.write("\n".join(lines) + "\n")
    print("\n".join(lines))
    plot(run, out, d, jumps, gyro)
    print("CSV files: %s" % out)


if __name__ == "__main__":
    main()
