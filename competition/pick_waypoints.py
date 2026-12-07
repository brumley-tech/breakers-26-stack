#!/usr/bin/env python3
"""
pick_waypoints.py - turn RViz clicks on the SAVED map into WAYPOINTS lines.
No robot and no Nav2 needed. It also checks each point against the map
(free / unknown / wall, and the distance to the nearest wall).
NEVER run this while Nav2 is running: a 2D Goal Pose would send the robot off.
Output is also appended to picked_waypoints.txt.
"""
import argparse
import math
import os
import threading

import numpy as np
import yaml

CLEARANCE_WARN_M = 0.30     # warn if a wall is closer than this to the point


def read_pgm(path):
    with open(path, "rb") as f:
        data = f.read()
    tokens, pos = [], 0
    while len(tokens) < 4:                      # P5 width height maxval
        while data[pos:pos + 1].isspace():
            pos += 1
        if data[pos:pos + 1] == b"#":
            while data[pos:pos + 1] != b"\n":
                pos += 1
            continue
        start = pos
        while not data[pos:pos + 1].isspace():
            pos += 1
        tokens.append(data[start:pos])
    pos += 1
    if tokens[0] != b"P5":
        raise ValueError("only binary PGM (P5) is supported")
    w, h = int(tokens[1]), int(tokens[2])
    return np.frombuffer(data, dtype=np.uint8, count=w * h, offset=pos).reshape(h, w)


class SavedMap:
    def __init__(self, yaml_path, image_override=None):
        with open(yaml_path) as f:
            meta = yaml.safe_load(f)
        img = image_override or meta["image"]
        if not os.path.isabs(img):
            img = os.path.join(os.path.dirname(os.path.abspath(yaml_path)), img)
        self.pix = read_pgm(img)
        self.res = float(meta["resolution"])
        self.ox, self.oy = float(meta["origin"][0]), float(meta["origin"][1])
        self.h, self.w = self.pix.shape

    def cell(self, x, y):
        c = int(math.floor((x - self.ox) / self.res))
        r = self.h - 1 - int(math.floor((y - self.oy) / self.res))
        return r, c

    def check(self, x, y):
        """Returns (status, distance_to_nearest_wall_m)."""
        r, c = self.cell(x, y)
        if not (0 <= r < self.h and 0 <= c < self.w):
            return "OUTSIDE MAP", 0.0
        v = self.pix[r, c]
        if v < 50:
            return "INSIDE A WALL", 0.0
        status = "free" if v >= 250 else "UNKNOWN AREA"
        n = int(0.8 / self.res)
        r0, r1 = max(0, r - n), min(self.h, r + n + 1)
        c0, c1 = max(0, c - n), min(self.w, c + n + 1)
        rr, cc = np.nonzero(self.pix[r0:r1, c0:c1] < 50)
        if rr.size == 0:
            return status, 0.8
        d = np.hypot(rr + r0 - r, cc + c0 - c).min() * self.res
        return status, float(d)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--map", required=True, help="path to the map yaml")
    ap.add_argument("--image", help="pgm path if the yaml's image: line is wrong")
    args = ap.parse_args()
    smap = SavedMap(args.map, args.image)

    import rclpy
    from geometry_msgs.msg import PoseStamped

    rclpy.init()
    node = rclpy.create_node("pick_waypoints")
    latest, got = {}, threading.Event()

    def cb(msg):
        latest["m"] = msg
        got.set()

    node.create_subscription(PoseStamped, "/goal_pose", cb, 10)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

    print("Click a point in RViz (2D Goal Pose, click AND drag). Ctrl+C to quit.")
    try:
        while True:
            got.wait()
            got.clear()
            m = latest["m"]
            if m.header.frame_id != "map":
                print(f"  ignored: frame is '{m.header.frame_id}', set RViz Fixed Frame to map")
                continue
            p, q = m.pose.position, m.pose.orientation
            yaw = math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y),
                                          1 - 2 * (q.y * q.y + q.z * q.z)))
            status, dist = smap.check(p.x, p.y)
            print(f"  x={p.x:.3f} y={p.y:.3f} yaw={yaw:.0f} deg | {status}, "
                  f"nearest wall {dist:.2f} m")
            if status != "free":
                print("  !! not a free cell - pick another point")
            elif dist < CLEARANCE_WARN_M:
                print(f"  !! closer than {CLEARANCE_WARN_M} m to a wall - risky for your robot")
            name = input("  name for this point (Enter = skip): ").strip()
            if not name:
                continue
            line = (f'    "{name}": ({p.x:.3f}, {p.y:.3f}, 0.0, 0.0, '
                    f'{q.z:.4f}, {q.w:.4f}),  # yaw {yaw:.0f} deg')
            print(line)
            with open("picked_waypoints.txt", "a") as f:
                f.write(line + "\n")
            got.clear()
    except (KeyboardInterrupt, EOFError):
        pass
    rclpy.shutdown()


if __name__ == "__main__":
    main()