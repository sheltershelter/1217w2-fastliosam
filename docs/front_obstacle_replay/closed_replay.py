"""Close the local-map, lattice, controller and virtual vehicle loop over bag scenes."""
import argparse
from bisect import bisect_left, bisect_right
from contextlib import contextmanager
from dataclasses import dataclass
import gzip
import json
import math
import os
from pathlib import Path
import selectors
import subprocess
import sys
import time

import numpy as np
import rclpy
from builtin_interfaces.msg import Time
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import QoSProfile, DurabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header
import yaml

from bag_data import BAG, GRID, NSEC, RAW, ROOT, SCAN, Bag, clock, header_ns, reproject, rotate, time_ns
from open_replay import Detector, MODES, cell_indices

PARAMS = ROOT / "install/common/share/common/config/scout_mini_navigation.yaml"
MAP_BIN = ROOT / "install/grid_cost_map/lib/grid_cost_map/build_cost_map"
MAP_FILTERS = ROOT / "install/grid_cost_map/share/grid_cost_map/config/legacy_terrain_filters.yaml"
DT = 0.05
PLAN_PERIOD = 2
BODY = np.array([0.348, 0.29])
BOLLARD_MIN = np.array([12.25, -1.18, 0.05])
BOLLARD_MAX = np.array([12.93, -0.55, 0.60])
SCENES = {
    # Each tuple is warmup, start of free running, end, and recorded goal number.
    "bollard": ("13:59:18.500", "13:59:21.300", "13:59:27.000", 4),
    "bollard_early": ("13:59:15.000", "13:59:19.000", "13:59:27.000", 4),
    "turn2": ("13:57:18.000", "13:57:21.000", "13:57:31.000", 2),
    "turn4": ("13:58:46.500", "13:58:49.500", "13:59:01.500", 4),
}
ALL_MODES = {"terrain": 0, **MODES}


@dataclass
class Scan:
    receive: int
    stamp: int
    original: tuple
    raw: np.ndarray
    points: np.ndarray


def stamp_msg(ns):
    return Time(sec=ns // NSEC, nanosec=ns % NSEC)


def cloud(points, frame, stamp):
    values = np.zeros((len(points), 4), dtype="<f4")
    values[:, :3] = points
    return PointCloud2(header=Header(frame_id=frame, stamp=stamp_msg(stamp)),
                       height=1, width=len(values), point_step=16, row_step=16 * len(values),
                       is_dense=True, data=values.tobytes(),
                       fields=[PointField(name=name, offset=i * 4, datatype=PointField.FLOAT32, count=1)
                               for i, name in enumerate(("x", "y", "z", "intensity"))])


def integrate(pose, v, w, dt):
    # Exact constant-twist update, as in the existing navigation_map_sim bench.
    x, y, a = pose
    da = w * dt
    middle = a + da / 2
    distance = v * dt * (math.sin(da / 2) / (da / 2) if abs(da) > 1e-9 else 1)
    return np.array([x + distance * math.cos(middle), y + distance * math.sin(middle),
                     math.atan2(math.sin(a + da), math.cos(a + da))])


def rectangle_clearance(obstacles, pose):
    if not len(obstacles):
        return None
    body_xy = (obstacles - pose[:2]) @ rotate(-pose[2])
    excess = np.abs(body_xy) - BODY
    signed = np.linalg.norm(np.maximum(excess, 0), axis=1) + np.minimum(np.max(excess, axis=1), 0)
    return float(signed.min())


def lateral_offset(center, offset):
    center, offset = np.asarray(center), np.asarray(offset)
    if len(center) < 2 or not len(offset):
        return None
    tangents = np.diff(center, axis=0)
    length2 = np.sum(tangents ** 2, axis=1)
    keep = length2 > 1e-8
    if not np.any(keep):
        return None
    a, t, length2 = center[:-1][keep], tangents[keep], length2[keep]
    delta = offset[:, None] - a
    fraction = np.clip(np.sum(delta * t, axis=2) / length2, 0, 1)
    nearest = np.argmin(np.sum((delta - fraction[:, :, None] * t) ** 2, axis=2), axis=1)
    d = delta[np.arange(len(offset)), nearest]
    tangent = t[nearest]
    return float(np.median((tangent[:, 0] * d[:, 1] - tangent[:, 1] * d[:, 0]) / np.sqrt(length2[nearest])))


def read_scans(bag, start, end):
    scans = []
    for entry in bag.scans[SCAN][1]:
        stamp, recv, _, _ = entry
        if not start - NSEC <= recv <= end:
            continue
        original = bag.ndt_at_scan(stamp)
        if original is None:
            continue
        raw = bag.match(RAW, stamp)
        ground = bag.load_raw(raw) if raw and raw[1] <= recv else np.empty((0, 3), dtype=np.float32)
        scans.append(Scan(max(recv, original[3]), stamp, original[:3], ground, bag.load_scan(entry)))
    if not scans:
        raise ValueError("No usable scans in the scene")
    return sorted(scans, key=lambda scan: scan.receive)


def bag_state(bag, ns):
    # Recorded NDT data are used for pre-roll and for scoring viewpoint drift only.
    i = bisect_left(bag.pose_stamps, ns)
    a, b = bag.pose_stamps[i - 1:i + 1]
    p, q = np.array(bag.pose[a][:3]), np.array(bag.pose[b][:3])
    q[2] = p[2] + math.atan2(math.sin(q[2] - p[2]), math.cos(q[2] - p[2]))
    return p + (q - p) * ((ns - a) / (b - a)), bag.wheels.at(ns)[1]


@contextmanager
def child(*command, log, pipe=False):
    with log.open("w") as logs:
        with subprocess.Popen(command, stdin=subprocess.PIPE if pipe else subprocess.DEVNULL,
                              stdout=subprocess.PIPE if pipe else logs, stderr=logs,
                              text=True, bufsize=1) as proc:
            try:
                yield proc
            finally:
                if proc.stdin:
                    proc.stdin.close()
                try:
                    if pipe:
                        proc.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    pass
                if proc.poll() is None:
                    proc.terminate()
                    try:
                        proc.wait(timeout=3)
                    except subprocess.TimeoutExpired:
                        proc.kill()
                        proc.wait()


class Stepper:
    def __init__(self, proc):
        self.proc = proc

    def send(self, command):
        self.proc.stdin.write(command + "\n")
        self.proc.stdin.flush()
        with selectors.DefaultSelector() as wait:
            wait.register(self.proc.stdout, selectors.EVENT_READ)
            if not wait.select(8):
                raise RuntimeError("Planner/controller step timed out")
            line = self.proc.stdout.readline()
        if not line.startswith("@ "):
            raise RuntimeError(f"Planner/controller protocol failed ({self.proc.poll()}): {line!r}")
        return json.loads(line[2:])

    def route(self, stamp, goal, route):
        self.send(f"route {stamp} {goal[0]} {goal[1]} {len(route)} " +
                  " ".join(str(x) for vertex in route for x in vertex))

    def step(self, ns, pose, v, w, grid=None, costs=None, *,
             plan_without_map=False, ground_observed=None):
        operation = "drop_map" if plan_without_map else ("step_ground" if ground_observed is not None else "step")
        args = [operation, ns, *pose, v, w, int(grid is not None or plan_without_map)]
        if ground_observed is not None:
            args.append(int(ground_observed))
        if grid is not None:
            info = grid.info
            args.extend([info.resolution, info.width, info.height,
                         info.origin.position.x, info.origin.position.y, costs.tobytes().hex()])
        reply = self.send(" ".join(map(str, args)))
        for key in ("control_timing", "planning_timing"):
            if key in reply:
                timing = reply[key]
                if timing["stamp_ns"] != ns or timing["odom_accepted_age_sec"] != 0:
                    raise RuntimeError(f"Simulated odom/time not accepted at {ns}: {key} {timing}")
        return reply


class Terrain:
    def __init__(self, params, out, front=False):
        self.front = front
        self.params = params
        self.config = yaml.safe_load(params.read_text())
        self.node = rclpy.create_node("offline_terrain_input")
        self.process = child(str(MAP_BIN), "--ros-args", "--params-file", str(MAP_FILTERS),
                             "--params-file", str(params), "-p", f"enable_front_obstacle_layer:={str(front).lower()}",
                             "-r", f"{SCAN}:=/offline/scan", "-r", f"{GRID}:=/offline/base_grid",
                             "-r", "/rslidar_points_fairy:=/offline/raw",
                             log=out / ("terrain-front.log" if front else "terrain.log"))
        self.global_grid = None
        self.local_grid = None
        latch = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.global_pub = self.node.create_publisher(PointCloud2, "/global_laser_cloud_map", latch)
        self.scan_pub = self.node.create_publisher(PointCloud2, "/offline/scan", 1)
        self.raw_pub = self.node.create_publisher(PointCloud2, "/offline/raw", 1)
        self.node.create_subscription(OccupancyGrid, "/grid_cost_map/global_occupancy_grid_map",
                                      lambda msg: setattr(self, "global_grid", msg), latch)
        self.node.create_subscription(OccupancyGrid, "/offline/base_grid",
                                      lambda msg: setattr(self, "local_grid", msg), 1)
        self.sequence = 0

    def wait(self, predicate):
        end = time.monotonic() + 10
        while not predicate():
            if self.proc.poll() is not None:
                raise RuntimeError("Terrain node exited. See terrain.log.")
            if time.monotonic() > end:
                raise RuntimeError("Timed out waiting for terrain node")
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def __enter__(self):
        self.proc = self.process.__enter__()
        try:
            self.wait(lambda: self.global_pub.get_subscription_count() and self.scan_pub.get_subscription_count() and
                      (not self.front or self.raw_pub.get_subscription_count()))
            # A flat startup cloud opens BuildCostMap's local-map gate. The resulting
            # global grid is unused. The planner receives the recorded fixed route.
            xy = np.arange(-3.0, 3.01, 0.1)
            x, y = np.meshgrid(xy, xy)
            seed = np.column_stack((x.ravel(), y.ravel(), np.zeros(x.size)))
            self.global_pub.publish(cloud(seed, "map", 1))
            self.wait(lambda: self.global_grid is not None and self.global_grid.info.width > 0)
            return self
        except BaseException:
            self.process.__exit__(*sys.exc_info())
            self.node.destroy_node()
            raise

    def get(self, points, raw=None):
        self.sequence += 1
        if self.front and raw is not None:
            self.raw_pub.publish(cloud(raw, "veh", self.sequence * 1000))
            # The verification supplies a raw callback ahead of its processed scan.
            time.sleep(0.025)
        self.scan_pub.publish(cloud(points, "veh", self.sequence * 1000))
        self.wait(lambda: self.local_grid is not None and header_ns(self.local_grid.header) == self.sequence * 1000)
        if not self.local_grid.info.width:
            raise RuntimeError("Terrain node returned an empty local map")
        return self.local_grid

    def __exit__(self, *exc):
        self.process.__exit__(*exc)
        self.node.destroy_node()


def bollard_points(scans):
    surveyed = []
    # The box isolates the known bollard cluster on the selected close frames.
    for scan in scans:
        if time_ns("13:59:22.180") <= scan.receive <= time_ns("13:59:22.800"):
            world = reproject(scan.points, scan.original, (0, 0, 0))
            in_object = ((world >= BOLLARD_MIN) & (world <= BOLLARD_MAX)).all(axis=1)
            surveyed.append(world[in_object, :2])
    points = np.concatenate(surveyed)
    if len(points) < 12:
        raise ValueError("Bollard region lacks support in the selected bag scans")
    # Scoring only. No points from future scans are fed back to the detector.
    return np.unique(np.round(points, 2), axis=0)


def run_case(name, mode, start, free, end, goal, route, scans, state_at, obstacles, terrain,
             detect, build, output, params, fixture=None, support=(1.5, 45)):
    times = [scan.receive for scan in scans]
    pose, (v, w) = state_at(start)
    pose = np.array(pose)
    trace = []
    geom = dict(goal=list(goal), route=[list(p) for p in route], scoring_points=obstacles.tolist())
    grid = counts = marking = None
    unsigned_costs = None
    finish_reason = "window_end"
    chosen_offset = None
    with child(str((build / "replay_step").resolve()), "--ros-args", "--params-file", str(params),
               "-r", "/cmd_vel:=/offline/command", "-r", "/brake:=/offline/brake",
               log=output / f"{name}-{mode}.log", pipe=True) as proc:
        stepper = Stepper(proc)
        stepper.route(start - 1, goal, route)
        for i, now in enumerate(range(start, end + 1, round(DT * NSEC))):
            warmup = now < free
            rec_pose, recorded_twist = state_at(now)
            if warmup or now == free:
                pose = rec_pose.copy()
                v, w = recorded_twist
            choice = bisect_right(times, now) - 1
            if choice < 0:
                raise ValueError(f"No causally available scan at {clock(now)}")
            scene_scan = scans[choice]
            drift = float(np.linalg.norm(pose[:2] - scene_scan.original[:2]))
            da = pose[2] - scene_scan.original[2]
            yaw_drift = math.degrees(abs(math.atan2(math.sin(da), math.cos(da))))
            if i % PLAN_PERIOD == 0 and support and (drift > support[0] or yaw_drift > support[1]):
                finish_reason = "viewpoint_support"
                geom["support_exit"] = dict(time=clock(now), t_s=(now - free) / NSEC,
                                            drift=drift, yaw_drift=yaw_drift)
                break

            speed, yaw_rate = float(v), float(w)
            plan = i % PLAN_PERIOD == 0
            if plan:
                points = reproject(scene_scan.points, scene_scan.original, pose)
                ground = reproject(scene_scan.raw, scene_scan.original, pose)
                if fixture is not None:
                    points = np.vstack((points, reproject(fixture, (0, 0, 0), pose)))
                labels = detect(ground, points, speed, yaw_rate)
                grid = terrain.get(points)
                costs = np.array(grid.data, dtype=np.int8)
                marked = (labels & ALL_MODES[mode]) != 0
                cells = np.unique(cell_indices(points[marked, :2], grid.info))
                changed = int(np.count_nonzero(costs[cells] != 100))
                crossed_threshold = int(np.count_nonzero(costs[cells] <= 50))
                costs[cells] = 100
                unsigned_costs = costs
                counts = {key: int(np.count_nonzero(labels & bit))
                          for key, bit in (("fixed", 1), ("extension", 2), ("sweep", 4))}
                target = None
                if fixture is not None:
                    target = int(np.count_nonzero(marked[-len(fixture):]))
                elif name.startswith("bollard"):
                    world = reproject(points[marked], pose, (0, 0, 0))
                    target = int(np.count_nonzero(((world >= BOLLARD_MIN) & (world <= BOLLARD_MAX)).all(axis=1)))
                marking = dict(marked_points=int(np.count_nonzero(marked)), marked_cells=len(cells),
                               changed_cells=changed, crossed_threshold=crossed_threshold,
                               target_marked_points=target)
            response = stepper.step(now, pose, speed, yaw_rate, grid if plan else None, unsigned_costs)
            control = response["control"]
            actuation = response["actuation"]
            if not (actuation["brake"] == control["brake"] and
                    math.isclose(actuation["v"], control["command_linear_mps"], abs_tol=1e-8) and
                    math.isclose(actuation["w"], control["command_angular_radps"], abs_tol=1e-8)):
                raise RuntimeError("Published actuation does not match controller diagnostics")
            declared = control["stamp_ns"]
            assert declared == now
            if plan:
                chosen_offset = lateral_offset(response["center"], response["offset"])
            row = dict(ns=now, t_s=(now - free) / NSEC, time=clock(now), phase="warmup" if warmup else "closed",
                       scan_ns=scene_scan.stamp, scan_receive_ns=scene_scan.receive,
                       pose=pose.tolist(), v=speed, w=yaw_rate, drift_m=drift, yaw_drift_deg=yaw_drift,
                       plan=plan, counts=counts if plan else None, marking=marking if plan else None,
                       path=response.get("path") if plan else None, offset_m=chosen_offset,
                       control=control, actuation=actuation, clearance_m=rectangle_clearance(obstacles, pose))
            trace.append(row)
            v, w = (0.0, 0.0) if actuation["brake"] else (actuation["v"], actuation["w"])
            if not warmup:
                pose = integrate(pose, v, w, DT)

    result = dict(scene=name, mode=mode, free_ns=free, finish_reason=finish_reason, geometry=geom, trace=trace)
    with gzip.open(output / f"{name}-{mode}.json.gz", "wt") as stream:
        json.dump(result, stream, ensure_ascii=False, allow_nan=False, separators=(",", ":"))
    print(name, mode, finish_reason, len(trace), flush=True)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bag", type=Path, default=BAG)
    parser.add_argument("--params", type=Path, default=PARAMS)
    parser.add_argument("--build", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--scene", choices=(*SCENES, "fixtures"), action="append")
    parser.add_argument("--mode", choices=ALL_MODES, action="append")
    parser.add_argument("--domain", type=int, default=181)
    args = parser.parse_args()
    if not 1 <= args.domain <= 232:
        parser.error("Choose a nonzero, unused ROS domain between 1 and 232")
    os.environ.update(ROS_LOCALHOST_ONLY="1", ROS_DOMAIN_ID=str(args.domain), RCUTILS_LOGGING_USE_STDOUT="0")
    args.out.mkdir(parents=True, exist_ok=True)
    rclpy.init(args=[])
    bag = Bag(args.bag)
    try:
        with Terrain(args.params, args.out) as terrain:
            ground_z = terrain.config["/grid_cost_map"]["ros__parameters"]["local_ground_z"]
            detector = Detector(args.build / "libreplay_detector.so", ground_z)
            for name in args.scene or (*SCENES, "fixtures"):
                if name == "fixtures":
                    from fixtures import run_fixtures
                    run_fixtures(bag, terrain, detector, args)
                    continue
                a, b, c, goal_number = SCENES[name]
                start, free, end = map(time_ns, (a, b, c))
                goal_stamp, goal_msg = bag.goals[goal_number - 1]
                _, route_msg = bag.routes.at(max(start, goal_stamp + NSEC))
                assert header_ns(route_msg.header) == header_ns(goal_msg.header)
                route = [(p.pose.position.x, p.pose.position.y, p.pose.position.z) for p in route_msg.poses]
                goal = (goal_msg.pose.position.x, goal_msg.pose.position.y)
                scans = read_scans(bag, start, end)
                obstacles = bollard_points(scans) if name.startswith("bollard") else np.empty((0, 2))
                for mode in args.mode or ALL_MODES:
                    run_case(name, mode, start, free, end, goal, route, scans,
                             lambda ns: bag_state(bag, ns), obstacles, terrain, detector,
                             args.build, args.out, args.params)
    finally:
        bag.close()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
