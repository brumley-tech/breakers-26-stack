#!/usr/bin/env python3
"""
mission.py - autonomous game-field run (py_trees + Nav2) on map_12. ROS 2 Jazzy.
    sudo apt install ros-jazzy-py-trees ros-jazzy-nav2-msgs

Before running: Nav2 is up with map_12, AMCL is localized (initial_pose is set
in nav2_params.yaml) and the robot stands in the start box.

    export ROS_DOMAIN_ID=42
    source /opt/ros/jazzy/setup.bash
    python3 mission.py --check             # list waypoints still missing
    python3 mission.py --steps             # list the step names
    python3 mission.py --until Go_g1       # run only up to (and incl.) a step
    python3 mission.py                     # full mission

Course:
  start -> detection screen -> read waste type (YOU CONFIRM IT) -> g1
  -> loading station (metallic = 1 red, organic = 2 green, plastic = 3 blue)
  -> wait for loading -> route (guide points + ramp 1 + ramp 2)
  -> offload station (metallic -> 7, organic -> 8, plastic -> 9)
  -> wait for offloading -> done
Loading / offloading is done by the organizers: the robot only arrives and waits.

Detection: the detector node publishes class names on /detections/class. The
mission listens for DETECT_WINDOW_SEC, takes the most frequent class, shows it
and asks "Is this correct?". Enter / y = yes. n = no -> it asks which is the
correct one. You can also type the right letter straight away. If nothing was
detected it simply asks you.

Problems on the way:
  * Nav2 aborts / rejects / a leg times out -> clear costmaps, re-send the goal
    (Nav2 re-plans from where the robot is now, which also realigns it after a
    slip). After GOAL_RETRIES failed retries the waypoint is SKIPPED and the
    mission carries on, all the way to the offload.
  * Nav2 not running at all -> the mission stops (nothing can work).
  * Ctrl+C -> cancels the current Nav2 goal so the robot stops.
"""
import argparse
import math
import select
import sys
import time
from collections import Counter

import py_trees
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

TODO = None  # a waypoint not recorded yet

# ---------------------------------------------------------------------------
# WAYPOINTS: name -> (x, y, qx, qy, qz, qw) in the "map" frame of map_12.
# Start pose (for amcl initial_pose in nav2_params.yaml, NOT used by the tree):
#   x -0.029, y -0.036, yaw -99 deg (= -1.728 rad)  - only if you place the
#   robot that way; otherwise use the pose you really place it at.
# ---------------------------------------------------------------------------
WAYPOINTS = {
    # detection pose re-recorded from /goal_pose
    "detection":        (-0.1035, -0.6575, 0.0, 0.0, -0.7698,  0.6382),
    "g1":               (-1.1550, -0.3970, 0.0, 0.0,  0.9936,  0.1128),

    # Loading stations: metallic = 1 red, organic = 2 green, plastic = 3 blue
    "metallic":         (-1.3116,  0.4656, 0.0, 0.0,  0.6181,  0.7861),
    # organic: used the first of the two poses recorded in the green screenshot.
    # The last one recorded there was (-2.3183, -0.0831, 0.0, 0.0, 0.9991, 0.0424)
    "organic":          (-1.7616,  0.4558, 0.0, 0.0,  0.6319,  0.7750),
    "plastic":          (-2.2513,  0.7075, 0.0, 0.0,  0.6586,  0.7525),

    # Route after loading: grass, dynamic obstacles, ramp 1, ramp 2, guide points
    "grass_start":      (-2.1219,  1.1928, 0.0, 0.0,  0.6538,  0.7567),
    "grass_mid":        (-1.9335,  1.9728, 0.0, 0.0,  0.6436,  0.7654),
    "grass_end":        (-1.6820,  3.1451, 0.0, 0.0,  0.6853,  0.7283),
    "dyn_start":        (-1.3129,  3.7956, 0.0, 0.0,  0.6783,  0.7348),
    "dyn_mid":          (-1.4388,  3.9725, 0.0, 0.0,  0.6528,  0.7575),
    "ramp1_start":      (-1.2229,  4.7367, 0.0, 0.0, -0.0127,  0.9999),
    "ramp1_mid":        (-0.4202,  4.7110, 0.0, 0.0, -0.0407,  0.9992),
    "ramp1_end":        ( 0.7828,  4.5920, 0.0, 0.0, -0.0505,  0.9987),
    "g4":               ( 0.6495,  3.8212, 0.0, 0.0, -0.7399,  0.6727),
    "ramp2_start":      (-0.0600,  3.3837, 0.0, 0.0, -0.7474,  0.6644),
    "ramp2_mid":        (-0.1937,  2.4229, 0.0, 0.0, -0.7231,  0.6908),
    "ramp2_end":        (-0.2756,  1.8161, 0.0, 0.0, -0.7452,  0.6669),
    "g5":               (-1.3791,  2.0343, 0.0, 0.0,  0.9917,  0.1283),
    "g6":               (-1.3820,  1.3150, 0.0, 0.0, -0.7658,  0.6430),
    "g7":               (-0.5763,  1.2566, 0.0, 0.0, -0.0489,  0.9988),

    # Offload stations (7 = metallic, 8 = organic, 9 = plastic).
    # offload_mid is still the OLD recorded point (not re-recorded yet). A metallic
    # load skips it and goes straight to metallic_offload after g7.
    "offload_mid":      (-0.432,   0.901,  0.0, 0.0, -0.7765,  0.6301),
    "metallic_offload": ( 0.4583,  1.1000, 0.0, 0.0, -0.0761,  0.9971),
    "organic_offload":  ( 0.3039,  0.5336, 0.0, 0.0, -0.1069,  0.9943),
    "plastic_offload":  (-0.6796,  0.0849, 0.0, 0.0, -0.7674,  0.6412),
}

# Waypoints between the loading station and the offload, in order.
ROUTE_AFTER_LOADING = ["grass_start", "grass_mid", "grass_end",
                       "dyn_start", "dyn_mid",
                       "ramp1_start", "ramp1_mid", "ramp1_end", "g4",
                       "ramp2_start", "ramp2_mid", "ramp2_end",
                       "g5", "g6", "g7"]

# Wait for the gate to be opened by the judges AFTER this waypoint of the route
# (None = no gate wait). Set it once you know where the gate is.
GATE_WAIT_AFTER = None

# --- waste detection ---------------------------------------------------------
# Topic with the detector's class name (std_msgs/String), published by
# detector_node.py. None = always type the answer in the terminal.
DETECT_TOPIC = "/detections/class"
DETECT_WINDOW_SEC = 5.0     # listen this long, then take the most frequent class

# Typed answers (+ Enter). Letters or colours both work.
STATION_KEYS = {"m": "metallic", "r": "metallic",
                "o": "organic", "g": "organic",
                "p": "plastic", "b": "plastic"}
# Words recognised inside a detection message. Model classes: metal, organic, plastic
WASTE_WORDS = {"metal": "metallic", "red": "metallic",
               "organic": "organic", "green": "organic",
               "plastic": "plastic", "blue": "plastic"}

# At the loading / offloading station the robot stops and waits for YOU to press
# Enter. If nobody confirms, it carries on by itself after this many seconds
# (None = wait forever).
LOAD_CONFIRM_TIMEOUT_SEC = 120.0
OFFLOAD_CONFIRM_TIMEOUT_SEC = 120.0

# --- navigation --------------------------------------------------------------
GOAL_RETRIES = 3            # extra attempts per waypoint before giving up on it
SKIP_FAILED_LEGS = True     # True = after the retries skip that waypoint and go on
SERVER_TIMEOUT_SEC = 30.0   # how long to wait for Nav2 before giving up
LEG_TIMEOUT_SEC = 60.0      # max time for one leg before cancel + retry
LEG_TIMEOUTS = {            # slower / harder legs get longer
    "ramp1_start": 90.0, "ramp1_mid": 90.0, "ramp1_end": 90.0,
    "ramp2_start": 90.0, "ramp2_mid": 90.0, "ramp2_end": 90.0,
}
RETRY_DELAY_SEC = 1.0       # pause after clearing costmaps before re-sending

# --- gate detection from the lidar (only used if GATE_WAIT_AFTER is set) -----
DOOR_CONE_DEG = 15.0        # half-angle of the cone checked in front of the robot
DOOR_CONE_CENTER_RAD = 0.0  # direction of "forward" in the scan
DOOR_OPEN_DIST = 1.0        # m: nearest return in the cone must exceed this
DOOR_CLEAR_SEC = 1.0
DOOR_TIMEOUT_SEC = 120.0


def normalise_waste(text):
    t = text.strip().lower()
    for word, kind in WASTE_WORDS.items():
        if word in t:
            return kind
    return None


def make_pose(name):
    x, y, qx, qy, qz, qw = WAYPOINTS[name]
    ps = PoseStamped()
    ps.header.frame_id = "map"
    ps.pose.position.x = float(x)
    ps.pose.position.y = float(y)
    ps.pose.orientation.x = float(qx)
    ps.pose.orientation.y = float(qy)
    ps.pose.orientation.z = float(qz)
    ps.pose.orientation.w = float(qw)
    return ps


def flush_stdin():
    """Drop stray keypresses typed earlier."""
    try:
        import termios
        termios.tcflush(sys.stdin, termios.TCIFLUSH)
    except Exception:
        pass


# ---------------------------------------------------------------------------
# Behaviours
# ---------------------------------------------------------------------------
class MoveTo(py_trees.behaviour.Behaviour):
    """NavigateToPose goal. `target` is a waypoint name or a function returning
    one at run time; `choices` lists every name it could return. `skip` is an
    optional function: if it returns True the step is passed over.

    On abort / rejection / leg timeout: clear the costmaps and re-send the goal
    (Nav2 re-plans from the robot's current pose). After GOAL_RETRIES retries
    the waypoint is skipped (SUCCESS) if `optional`, otherwise FAILURE."""

    def __init__(self, name, target, choices=None, skip=None, optional=SKIP_FAILED_LEGS):
        super().__init__(name)
        self.target = target
        self.choices = choices or ([target] if isinstance(target, str) else [])
        self.skip = skip
        self.optional = optional
        self.node = None
        self.client = None
        self.clear_clients = []
        self.wp = None
        self.skipped = False
        self.active = False
        self.goal_future = None
        self.result_future = None
        self.goal_handle = None
        self.attempts = 0
        self.pending_reason = None
        self.timeout = LEG_TIMEOUT_SEC
        self.wait_start = 0.0
        self.resend_at = 0.0
        self.leg_start = 0.0

    def setup(self, **kwargs):
        self.node = kwargs["node"]
        self.client = ActionClient(self.node, NavigateToPose, "navigate_to_pose")
        self.clear_clients = [
            self.node.create_client(
                ClearEntireCostmap, "/global_costmap/clear_entirely_global_costmap"),
            self.node.create_client(
                ClearEntireCostmap, "/local_costmap/clear_entirely_local_costmap"),
        ]

    def initialise(self):
        self.skipped = bool(self.skip and self.skip())
        self.goal_future = None
        self.result_future = None
        self.goal_handle = None
        self.attempts = 0
        self.pending_reason = None
        self.wait_start = time.time()
        self.resend_at = 0.0
        self.leg_start = time.time()
        if self.skipped:
            self.active = False
            self.node.get_logger().info(f"{self.name}: skipped")
            return
        self.wp = self.target() if callable(self.target) else self.target
        self.timeout = LEG_TIMEOUTS.get(self.wp, LEG_TIMEOUT_SEC)
        self.active = True
        self.node.get_logger().info(f"Moving to {self.wp}")

    def _send(self):
        goal = NavigateToPose.Goal()
        goal.pose = make_pose(self.wp)
        goal.pose.header.stamp = self.node.get_clock().now().to_msg()
        self.goal_handle = None
        self.result_future = None
        self.leg_start = time.time()
        self.goal_future = self.client.send_goal_async(goal)

    def _clear_costmaps(self):
        for c in self.clear_clients:
            if c.service_is_ready():
                c.call_async(ClearEntireCostmap.Request())

    def _retry_or_fail(self, reason):
        self.attempts += 1
        if self.attempts > GOAL_RETRIES:
            if self.optional:
                self.node.get_logger().error(
                    f"{self.wp}: {reason} - giving up, SKIPPING this waypoint")
                return py_trees.common.Status.SUCCESS
            self.node.get_logger().error(f"{self.wp}: {reason} - giving up")
            return py_trees.common.Status.FAILURE
        self.node.get_logger().warn(
            f"{self.wp}: {reason} - clearing costmaps, retry "
            f"{self.attempts}/{GOAL_RETRIES}")
        self._clear_costmaps()
        self.goal_future = None
        self.goal_handle = None
        self.result_future = None
        self.wait_start = time.time()
        self.resend_at = time.time() + RETRY_DELAY_SEC
        return py_trees.common.Status.RUNNING

    def update(self):
        if self.skipped:
            return py_trees.common.Status.SUCCESS

        # 1) (re)send the goal
        if self.goal_future is None:
            if time.time() < self.resend_at:
                return py_trees.common.Status.RUNNING
            if not self.client.server_is_ready():
                if time.time() - self.wait_start > SERVER_TIMEOUT_SEC:
                    self.node.get_logger().error("Nav2 navigate_to_pose not available")
                    return py_trees.common.Status.FAILURE
                return py_trees.common.Status.RUNNING
            self._send()
            return py_trees.common.Status.RUNNING

        # 2) wait for acceptance
        if self.goal_handle is None:
            if not self.goal_future.done():
                return py_trees.common.Status.RUNNING
            self.goal_handle = self.goal_future.result()
            if not self.goal_handle.accepted:
                return self._retry_or_fail("goal rejected")
            self.result_future = self.goal_handle.get_result_async()
            return py_trees.common.Status.RUNNING

        # 3) leg timeout: cancel, then retry once the cancel result arrives
        if (self.pending_reason is None and not self.result_future.done()
                and time.time() - self.leg_start > self.timeout):
            self.node.get_logger().warn(
                f"{self.wp}: no arrival after {self.timeout:.0f}s - cancelling")
            self.goal_handle.cancel_goal_async()
            self.pending_reason = f"timeout after {self.timeout:.0f}s"
            return py_trees.common.Status.RUNNING

        # 4) wait for the result
        if not self.result_future.done():
            return py_trees.common.Status.RUNNING

        status = self.result_future.result().status
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.pending_reason = None
            self.node.get_logger().info(f"Reached {self.wp}")
            return py_trees.common.Status.SUCCESS
        if self.pending_reason:
            reason, self.pending_reason = self.pending_reason, None
            return self._retry_or_fail(reason)
        return self._retry_or_fail(f"nav status {status}")

    def terminate(self, new_status):
        if new_status != py_trees.common.Status.INVALID:
            self.active = False
            return
        # Tree stopped mid-move (Ctrl+C): cancel the robot's goal
        if not self.active:
            return
        self.active = False
        gh = self.goal_handle
        gf = self.goal_future
        if gh is not None:
            gh.cancel_goal_async()
        elif gf is not None:
            def _cancel(fut):
                h = fut.result()
                if h is not None and h.accepted:
                    h.cancel_goal_async()
            gf.add_done_callback(_cancel)


class WaitSeconds(py_trees.behaviour.Behaviour):
    def __init__(self, name, seconds, why=""):
        super().__init__(name)
        self.seconds = seconds
        self.why = why
        self.start = 0.0
        self.node = None

    def setup(self, **kwargs):
        self.node = kwargs["node"]

    def initialise(self):
        self.start = time.time()
        self.node.get_logger().info(f"{self.name}: waiting {self.seconds}s {self.why}")

    def update(self):
        if time.time() - self.start >= self.seconds:
            return py_trees.common.Status.SUCCESS
        return py_trees.common.Status.RUNNING


class WaitForConfirm(py_trees.behaviour.Behaviour):
    """Stops and waits until you press Enter (loading / offloading is done).
    If `timeout` is set, it carries on by itself after that many seconds."""

    def __init__(self, name, prompt, timeout=None):
        super().__init__(name)
        self.prompt = prompt
        self.timeout = timeout
        self.start = 0.0
        self.node = None

    def setup(self, **kwargs):
        self.node = kwargs["node"]

    def initialise(self):
        flush_stdin()   # ignore Enter presses made while the robot was driving
        self.start = time.time()
        extra = (f" (continues by itself after {self.timeout:.0f}s)"
                 if self.timeout else "")
        print(f"\n>>> {self.prompt} - press Enter when done{extra}: ",
              end="", flush=True)

    def update(self):
        if select.select([sys.stdin], [], [], 0)[0]:
            sys.stdin.readline()
            print("    confirmed")
            return py_trees.common.Status.SUCCESS
        if self.timeout and time.time() - self.start >= self.timeout:
            self.node.get_logger().warn(
                f"{self.name}: no confirmation after {self.timeout:.0f}s - continuing")
            print("\n    timed out - continuing")
            return py_trees.common.Status.SUCCESS
        return py_trees.common.Status.RUNNING


class DetectWaste(py_trees.behaviour.Behaviour):
    """Listens to DETECT_TOPIC for DETECT_WINDOW_SEC, votes on the most frequent
    class, SHOWS it and asks if it is correct:
        Enter / y  -> accept
        n          -> asks which is the correct one
        a valid letter typed straight away -> that is the answer
    Nothing detected (or no topic) -> just asks. The result goes to the
    blackboard key 'station' as metallic / organic / plastic."""

    def __init__(self, name, key="station"):
        super().__init__(name)
        self.key = key
        self.bb = self.attach_blackboard_client(name=name)
        self.bb.register_key(key=key, access=py_trees.common.Access.WRITE)
        self.node = None
        self.counts = Counter()
        self.collecting = False
        self.stage = "listen"       # listen -> confirm -> choose
        self.guess = None
        self.start = 0.0

    def setup(self, **kwargs):
        self.node = kwargs["node"]
        if DETECT_TOPIC:
            self.node.create_subscription(String, DETECT_TOPIC, self._cb, 10)

    def _cb(self, msg):
        if not self.collecting:
            return
        kind = normalise_waste(msg.data)
        if kind:
            self.counts[kind] += 1

    def _ask_confirm(self):
        print(f"\n>>> DETECTED: {self.guess.upper()}   (votes: {dict(self.counts)})")
        print("    Is this correct?  Enter or y = yes, n = no "
              "(or type the right one: m/r, o/g, p/b): ", end="", flush=True)

    def _ask_choose(self):
        print("\n>>> Which is the CORRECT waste type?  m/r = metallic, "
              "o/g = organic, p/b = plastic, then Enter: ", end="", flush=True)

    def initialise(self):
        flush_stdin()
        self.counts.clear()
        self.guess = None
        self.start = time.time()
        if DETECT_TOPIC:
            self.stage = "listen"
            self.collecting = True
            self.node.get_logger().info(
                f"{self.name}: listening on {DETECT_TOPIC} for {DETECT_WINDOW_SEC}s")
        else:
            self.stage = "choose"
            self._ask_choose()

    def _accept(self, kind):
        self.bb.set(self.key, kind)
        print(f"    waste type: {kind}")
        return py_trees.common.Status.SUCCESS

    def update(self):
        if self.stage == "listen":
            if time.time() - self.start < DETECT_WINDOW_SEC:
                return py_trees.common.Status.RUNNING
            self.collecting = False
            if self.counts:
                self.guess = self.counts.most_common(1)[0][0]
                self.stage = "confirm"
                self._ask_confirm()
            else:
                print("\n[detection] nothing detected")
                self.stage = "choose"
                self._ask_choose()
            return py_trees.common.Status.RUNNING

        if not select.select([sys.stdin], [], [], 0)[0]:
            return py_trees.common.Status.RUNNING
        typed = sys.stdin.readline().strip().lower()

        if self.stage == "confirm":
            if typed in ("", "y", "yes"):
                return self._accept(self.guess)
            if typed in ("n", "no"):
                self.stage = "choose"
                self._ask_choose()
                return py_trees.common.Status.RUNNING
            if typed in STATION_KEYS:
                return self._accept(STATION_KEYS[typed])
            print(f"    '{typed}' not understood. Enter/y = yes, n = no: ",
                  end="", flush=True)
            return py_trees.common.Status.RUNNING

        # stage == "choose"
        if typed in STATION_KEYS:
            return self._accept(STATION_KEYS[typed])
        print(f"    '{typed}' is not valid ({', '.join(STATION_KEYS)}). Try again: ",
              end="", flush=True)
        return py_trees.common.Status.RUNNING

    def terminate(self, new_status):
        self.collecting = False


class WaitForDoor(py_trees.behaviour.Behaviour):
    """Stand in front of the closed gate and wait until the lidar sees a clear
    path ahead (the judges open it)."""

    def __init__(self, name):
        super().__init__(name)
        self.front = None
        self.start = 0.0
        self.clear_since = None
        self.last_log = 0.0
        self.node = None

    def setup(self, **kwargs):
        self.node = kwargs["node"]
        self.node.create_subscription(
            LaserScan, "scan", self._scan_cb, qos_profile_sensor_data)

    def _scan_cb(self, msg):
        half = math.radians(DOOR_CONE_DEG)
        nearest = None
        ang = msg.angle_min
        for r in msg.ranges:
            d = math.atan2(math.sin(ang - DOOR_CONE_CENTER_RAD),
                           math.cos(ang - DOOR_CONE_CENTER_RAD))
            ang += msg.angle_increment
            if abs(d) > half or math.isnan(r) or r < msg.range_min:
                continue
            if math.isinf(r) or r > msg.range_max:
                r = float("inf")
            nearest = r if nearest is None else min(nearest, r)
        self.front = nearest

    def initialise(self):
        self.start = time.time()
        self.clear_since = None
        self.last_log = 0.0
        self.node.get_logger().info("Waiting for the gate to open...")

    def update(self):
        now = time.time()
        if self.front is not None and self.front > DOOR_OPEN_DIST:
            self.clear_since = self.clear_since or now
            if now - self.clear_since >= DOOR_CLEAR_SEC:
                self.node.get_logger().info("Gate is open")
                return py_trees.common.Status.SUCCESS
        else:
            self.clear_since = None
        if now - self.last_log > 5.0:
            self.last_log = now
            self.node.get_logger().info(f"Gate closed? nearest ahead: {self.front}")
        if now - self.start > DOOR_TIMEOUT_SEC:
            self.node.get_logger().error("Gate did not open in time")
            return py_trees.common.Status.FAILURE
        return py_trees.common.Status.RUNNING


class Announce(py_trees.behaviour.Behaviour):
    def __init__(self, text):
        super().__init__(f"Announce_{text}")
        self.text = text

    def update(self):
        print(self.text)
        return py_trees.common.Status.SUCCESS


# ---------------------------------------------------------------------------
# Tree
# ---------------------------------------------------------------------------
def build_steps():
    bb = py_trees.blackboard.Client(name="mission_reader")
    bb.register_key(key="station", access=py_trees.common.Access.READ)

    station_wp = lambda: bb.station
    offload_wp = lambda: f"{bb.station}_offload"
    stations = ["metallic", "organic", "plastic"]

    if GATE_WAIT_AFTER and GATE_WAIT_AFTER not in ROUTE_AFTER_LOADING:
        sys.exit("GATE_WAIT_AFTER must be one of the names in ROUTE_AFTER_LOADING")

    steps = [
        MoveTo("Go_detection", "detection"),
        DetectWaste("DetectWaste"),
        MoveTo("Go_g1", "g1"),
        MoveTo("Go_station", station_wp, choices=stations),
        WaitForConfirm("Loading", "AT LOADING STATION - load the robot",
                       LOAD_CONFIRM_TIMEOUT_SEC),
    ]
    for n in ROUTE_AFTER_LOADING:
        steps.append(MoveTo(f"Go_{n}", n))
        if n == GATE_WAIT_AFTER:
            steps.append(WaitForDoor("WaitForGate"))
    steps += [
        MoveTo("Go_offload_mid", "offload_mid", skip=lambda: bb.station == "metallic"),
        MoveTo("Go_offload", offload_wp, choices=[f"{s}_offload" for s in stations]),
        WaitForConfirm("Offloading", "AT OFFLOAD STATION - offload the robot",
                       OFFLOAD_CONFIRM_TIMEOUT_SEC),
        Announce("Mission complete"),
    ]
    return steps


def build_tree(until=None):
    steps = build_steps()
    if until:
        names = [s.name for s in steps]
        if until not in names:
            sys.exit(f"Unknown step '{until}'. Use --steps to list them.")
        steps = steps[: names.index(until) + 1]
    root = py_trees.composites.Sequence("Mission", memory=True)
    root.add_children(steps)
    return root


def missing_waypoints(root):
    needed = set()
    for b in root.iterate():
        if isinstance(b, MoveTo):
            needed.update(b.choices)
    return sorted(n for n in needed if WAYPOINTS.get(n) is None)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--until", help="stop after this step, e.g. Go_g1")
    ap.add_argument("--steps", action="store_true", help="list step names and exit")
    ap.add_argument("--check", action="store_true", help="list missing waypoints and exit")
    args = ap.parse_args()

    root = build_tree(args.until)
    if args.steps:
        print("\n".join(c.name for c in root.children))
        return
    missing = missing_waypoints(root)
    if args.check or missing:
        if missing:
            print("Waypoints still to record:", ", ".join(missing))
            sys.exit(1)
        print("All needed waypoints are recorded.")
        return

    # Keep Python's own Ctrl+C handling so we can cancel the Nav2 goal cleanly
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("breakers_mission")
    tree = py_trees.trees.BehaviourTree(root)
    tree.setup(timeout=15.0, node=node)
    done = {"flag": False}

    def tick():
        tree.tick()
        status = tree.root.status
        if status == py_trees.common.Status.SUCCESS:
            node.get_logger().info("MISSION SUCCESS")
            done["flag"] = True
        elif status == py_trees.common.Status.FAILURE:
            node.get_logger().error("MISSION FAILED (see messages above)")
            done["flag"] = True

    node.create_timer(0.1, tick)
    try:
        while rclpy.ok() and not done["flag"]:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        node.get_logger().warn("Ctrl+C - stopping robot")
    finally:
        try:
            tree.root.stop(py_trees.common.Status.INVALID)   # cancels active goal
            for _ in range(10):                              # let the cancel go out
                rclpy.spin_once(node, timeout_sec=0.1)
        except Exception:
            pass
        tree.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()