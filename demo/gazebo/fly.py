"""Flies the scenario in a running Gazebo and records poses and every camera frame."""
import csv
import math
import queue
import sys
import threading
import time
from pathlib import Path

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.image_pb2 import Image as ImageMsg
from gz.msgs10.odometry_pb2 import Odometry
from gz.msgs10.twist_pb2 import Twist
from gz.transport13 import Node
from PIL import Image

from scenario import CRUISE, DRONES, END, FAIL_AT, FAILS

out = Path(sys.argv[1])
end = float(sys.argv[2]) if len(sys.argv) > 2 else END
node = Node()
done = threading.Event()
poses, frames = [], {}
work = queue.Queue(maxsize=400)
stamp = lambda m: m.header.stamp.sec + m.header.stamp.nsec / 1e9
clamp = lambda v, m: max(-m, min(m, v))


class Pilot:
    def __init__(self, i):
        self.i = i
        _, self.start, self.route, self.patrol, self.look = DRONES[i]
        self.step, self.dead = 0, False
        self.cmd = node.advertise(f"/drone{i}/cmd_vel", Twist)
        self.enable = node.advertise(f"/drone{i}/enable", Boolean)
        node.subscribe(Odometry, f"/model/drone{i}/odometry", self.update)

    def update(self, m):
        t, p, q = stamp(m), m.pose.position, m.pose.orientation
        poses.append((round(t, 3), self.i, p.x, p.y, p.z))
        if t >= end:
            done.set()
        if self.i == FAILS and t >= FAIL_AT:
            if not self.dead:
                off = Boolean()
                off.data = False
                self.enable.publish(off)
                self.dead = t
                print(f"drone {self.i}: power off at t={t:.3f}", flush=True)
            return
        cmd = Twist()
        if t >= self.start:
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            points = self.route + self.patrol
            tx, ty, tz = points[self.step]
            dx, dy, dz = tx - p.x, ty - p.y, tz - p.z
            distance = math.sqrt(dx * dx + dy * dy + dz * dz)
            cruising = self.step < len(self.route) - 1
            if distance < (8 if cruising else 1.5):
                if self.step + 1 < len(points):
                    self.step += 1
                elif self.patrol:
                    self.step = len(self.route)
            limit = CRUISE if self.step < len(self.route) else 2.0
            speed = min(limit, max(0.55 * distance, 6 if cruising else 0))
            k = speed / max(distance, 0.01)
            vx, vy, vz = dx * k, dy * k, dz * k
            arrived = self.step >= len(self.route) - 1 and math.hypot(dx, dy) < 25
            heading = math.atan2(self.look[1] - p.y, self.look[0] - p.x) if arrived else math.atan2(dy, dx)
            cmd.linear.x = vx * math.cos(yaw) + vy * math.sin(yaw)
            cmd.linear.y = -vx * math.sin(yaw) + vy * math.cos(yaw)
            cmd.linear.z = clamp(vz, 9)
            cmd.angular.z = clamp(1.2 * math.remainder(heading - yaw, 2 * math.pi), 0.8)
        self.cmd.publish(cmd)


def record(name, quality):
    (out / name).mkdir(parents=True, exist_ok=True)
    frames[name] = 0

    def cb(m):
        work.put((name, stamp(m), m.width, m.height, m.data, quality))

    node.subscribe(ImageMsg, f"/{name}", cb)


def writer():
    while True:
        name, t, w, h, data, quality = work.get()
        Image.frombytes("RGB", (w, h), data).save(out / name / f"{round(t * 1000):06d}.jpg", quality=quality)
        frames[name] += 1
        work.task_done()


for _ in range(2):
    threading.Thread(target=writer, daemon=True).start()
for name, quality in (("wide", 95), ("launch", 95), ("relay", 92), ("cam4", 38), ("cam5", 38)):
    record(name, quality)
node.subscribe(Odometry, "/model/wide/odometry", lambda m: poses.append(
    (round(stamp(m), 3), 0, m.pose.position.x, m.pose.position.y, m.pose.position.z,
     2 * math.atan2(m.pose.orientation.z, m.pose.orientation.w))))
pilots = [Pilot(i) for i in DRONES]
began = time.time()
while not done.wait(10):
    last = poses[-1][0] if poses else 0
    print(f"{time.time() - began:.0f}s wall, t={last:.1f}, frames {frames}", flush=True)
    if not poses and time.time() - began > 30:
        sys.exit("no data from Gazebo")
work.join()
with open(out / "poses.csv", "w", newline="") as f:
    csv.writer(f).writerows(sorted(poses, key=lambda p: (p[0], p[1])))
for i, (_, _, route, patrol, _) in DRONES.items():
    x, y, z = next(p[2:] for p in reversed(poses) if p[1] == i and p[0] <= min(end, FAIL_AT))
    off = min(math.dist((x, y, z), p) for p in [route[-1]] + patrol)
    if end >= FAIL_AT and off > 12:
        sys.exit(f"drone {i} is {off:.0f} m from its station: it crashed or its route is too long")
print("done", frames)
