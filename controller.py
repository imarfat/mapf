#!/usr/bin/env python3
"""Follow a timed makespan plan using measured Gazebo model poses."""

import argparse
import math
import signal
from contextlib import ExitStack
from itertools import combinations

from planner.common import MIN_ROBOT_SEPARATION, load_config, load_plan, point_segment_distance
from planner.reservations import interpolate
from planner.timing import ACCEL, POSITION_TOLERANCE, SPEED, TRACKING_LIMIT, YAW_ACCEL, YAW_RATE

PERIOD = 0.05  # simulation seconds
HEADING_TOLERANCE = 0.025  # rad
STOPPED_SPEED = 0.04  # m/s
BRAKE_MARGIN = 0.12  # s for feedback and drivetrain response
STOP = (0.0, 0.0)
TURN_ENTRY = 0.07  # m, inside both segments' tracking envelopes
STOP_DECISION = 0.40  # m, reject late releases during final braking


def rolling_speeds(route):
    """Eligible incoming drives and their speed through the next turn."""
    speeds = {}
    points = route["points"]
    for k, (a, b, c) in enumerate(zip(points, points[1:], points[2:])):
        incoming, outgoing = route["legs"][k:k+2]
        turn = outgoing["turn"]
        if outgoing["start"] > incoming["end"] + turn + 1e-8:
            continue  # preserve every scheduled wait
        before = math.atan2(b[1]-a[1], b[0]-a[0])
        after = math.atan2(c[1]-b[1], c[0]-b[0])
        if abs(math.remainder(after-before, math.tau)) > 1.75 or min(
                math.dist(a, b), math.dist(b, c)) < 0.60:
            continue
        # Limit the distance travelled during steering, including settling.
        speeds[k] = min(0.22, 0.12 / (turn + 0.20))
    return speeds


def rate_command(error, previous, limit, acceleration, dt):
    """Ramp toward the target, allowing time for the drive to respond."""
    margin = acceleration * BRAKE_MARGIN
    braking_limit = math.sqrt(margin**2 + 2 * acceleration * abs(error)) - margin
    desired = math.copysign(min(limit, braking_limit), error)
    change = acceleration * dt
    return max(previous - change, min(previous + change, desired))


class TimedFleet:
    """Execute straight drives in order, waiting for measured releases at shared passages."""

    def __init__(self, plan):
        self.routes = plan["routes"]
        count = len(self.routes)
        self.completed = [0] * count
        self.progress = [0.0] * count
        self.arrivals = [None] * count
        self.driving = [False] * count
        self.previous_commands = [STOP] * count
        self.previous_poses = None
        self.last_time = None
        self.corners = [rolling_speeds(route) for route in self.routes]
        self.turn_speed = [None] * count

    def commands(self, elapsed, poses):
        """Return (forward speed, yaw rate) per robot for one simulation-time sample."""
        if self.last_time is not None and elapsed < self.last_time:
            raise RuntimeError("Gazebo time reset. Restart from the planned start positions.")
        if self.last_time == elapsed:
            return self.previous_commands
        for i, j in combinations(range(len(poses)), 2):
            if math.dist(poses[i][:2], poses[j][:2]) < MIN_ROBOT_SEPARATION:
                raise RuntimeError(f"Robots {i + 1} and {j + 1} are below the separation limit.")

        # Observe the entire fleet before checking any departure. A released
        # prefix cannot be reclaimed, even if a later pose moves backwards.
        for i, pose in enumerate(poses):
            if self.driving[i]:
                k = self.completed[i]
                a, b = self.routes[i]["points"][k:k + 2]
                dx, dy = b[0] - a[0], b[1] - a[1]
                along = ((pose[0] - a[0]) * dx + (pose[1] - a[1]) * dy) / (dx*dx + dy*dy)
                self.progress[i] = max(self.progress[i], min(along, 1.0))
                suffix = interpolate(a, b, self.progress[i])
                if point_segment_distance(pose[:2], suffix, b) > TRACKING_LIMIT:
                    raise RuntimeError(f"Robot {i + 1} left its remaining drive segment.")

        dt = PERIOD if self.last_time is None else elapsed - self.last_time
        commands = [
            self._command(i, pose, elapsed, dt) for i, pose in enumerate(poses)
        ]
        self.previous_commands = commands
        self.previous_poses = tuple(poses)
        self.last_time = elapsed
        return commands

    def _released(self, other, count, fraction=None):
        if self.completed[other] >= count:
            return True
        return (fraction is not None and self.completed[other] == count - 1
                and self.driving[other] and self.progress[other] >= fraction)

    def _command(self, i, pose, elapsed, dt):
        route = self.routes[i]
        index = self.completed[i]
        position = pose[:2]
        origin = route["points"][index]
        if not self.driving[i] and math.dist(position, origin) > TRACKING_LIMIT:
            raise RuntimeError(f"Robot {i + 1} left its hold at waypoint {index}.")
        if index == len(route["legs"]):
            if self.arrivals[i] is None:
                self.arrivals[i] = elapsed
            return STOP

        leg = route["legs"][index]
        target = route["points"][index + 1]
        remaining = math.dist(position, target)
        linear, angular = self.previous_commands[i]
        if point_segment_distance(position, origin, target) > TRACKING_LIMIT:
            raise RuntimeError(f"Robot {i + 1} left its route on leg {index + 1}.")

        # A pivot can overlap a scheduled wait. Translation needs both permissions.
        heading = math.atan2(target[1] - pose[1], target[0] - pose[0])
        error = math.remainder(heading - pose[2], math.tau)
        if not self.driving[i]:
            if abs(error) > HEADING_TOLERANCE or abs(angular) > YAW_ACCEL * dt:
                return 0.0, rate_command(error, angular, YAW_RATE, YAW_ACCEL, dt)
            if elapsed < leg["start"] or any(
                not self._released(*gate) for gate in leg["requires"]
            ):
                return STOP
            self.driving[i] = True

        # A rolling turn owns the outgoing segment. Its measured progress
        # and remaining-segment checks use the same rules as a straight drive.
        speed = self.turn_speed[i]
        if speed is not None:
            if abs(error) > 0.04 or abs(angular) > 0.15:
                change = ACCEL * dt
                return (min(linear + change, max(linear - change, speed)),
                        rate_command(error, angular, YAW_RATE, YAW_ACCEL, dt))
            self.turn_speed[i] = None

        corner = self.corners[i].get(index)
        if corner is not None:
            outgoing = route["legs"][index + 1]
            if not all(self._released(*gate) for gate in outgoing["requires"]):
                if remaining < STOP_DECISION:
                    del self.corners[i][index]
            elif remaining < TURN_ENTRY:
                # The measured centre is within tolerance of the shared
                # endpoint. Transfer ownership only after every gate clears.
                self.completed[i] += 1
                self.progress[i] = 0.0
                self.turn_speed[i] = corner
                return self._command(i, pose, elapsed, dt)
            else:
                distance = remaining - TURN_ENTRY
                desired = max(corner, math.sqrt(corner**2 + 2*ACCEL*distance) - 0.10)
                change = ACCEL * dt
                forward = min(SPEED, linear + change, max(linear - change, desired))
                yaw = rate_command(error, angular, min(YAW_RATE, 3*abs(error)), YAW_ACCEL, dt)
                return forward, yaw

        if remaining <= POSITION_TOLERANCE:
            # A late robot keeps its reservation until it has actually settled.
            if linear > 0.0 or angular != 0.0:
                return (
                    rate_command(0.0, linear, SPEED, ACCEL, dt),
                    rate_command(0.0, angular, YAW_RATE, YAW_ACCEL, dt),
                )
            if self.previous_poses is not None:
                measured = math.dist(position, self.previous_poses[i][:2]) / dt
                if measured <= STOPPED_SPEED:
                    self.progress[i] = 0.0
                    self.completed[i] += 1
                    self.driving[i] = False
                    if self.completed[i] == len(route["legs"]):
                        self.arrivals[i] = elapsed
            return STOP

        # Feed back the bearing to the endpoint to correct small heading errors.
        yaw = rate_command(error, angular, min(YAW_RATE, 3 * abs(error)), YAW_ACCEL, dt)
        if abs(error) > 0.20:
            return 0.0, yaw
        speed = rate_command(remaining, linear, SPEED, ACCEL, dt)
        return speed, yaw


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--arm", action="store_true", help="Execute the saved plan in Gazebo. Without this flag the controller only monitors readiness.")
    options, ros_args = parser.parse_known_args(args)
    config = load_config()
    robots = config["robots"]
    plan = load_plan(config)
    fleet = TimedFleet(plan)

    # Keep the feedback law usable in offline tests without ROS or Gazebo.
    import rclpy
    from geometry_msgs.msg import TwistStamped
    from nav_msgs.msg import Odometry
    from rclpy.duration import Duration
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions

    from gazebo import WorldPoses

    stop_requested = False

    def request_stop(_signum, _frame):
        nonlocal stop_requested
        stop_requested = True

    with ExitStack() as cleanup:
        for signum in (signal.SIGINT, signal.SIGTERM):
            previous = signal.signal(signum, request_stop)
            cleanup.callback(signal.signal, signum, previous)
        rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
        cleanup.callback(rclpy.try_shutdown)
        node = Node("makespan_controller", parameter_overrides=[Parameter("use_sim_time", value=True)])
        cleanup.callback(node.destroy_node)
        poses = WorldPoses(robots)
        cleanup.callback(poses.close)
        logger = node.get_logger()
        publishers = []
        ready = set()
        for i, robot in enumerate(robots):
            namespace = robot["namespace"].rstrip("/")
            publishers.append(node.create_publisher(TwistStamped, namespace + "/cmd_vel", 10))
            node.create_subscription(
                Odometry, namespace + "/platform/odom",
                lambda _msg, index=i: ready.add(index), qos_profile_sensor_data,
            )

        def publish(commands):
            stamp = node.get_clock().now().to_msg()
            for publisher, (speed, yaw) in zip(publishers, commands):
                msg = TwistStamped()
                msg.header.stamp = stamp
                msg.header.frame_id = "base_link"
                msg.twist.linear.x = speed
                msg.twist.angular.z = yaw
                publisher.publish(msg)

        start = None
        mode = "Armed" if options.arm else "Disarmed"
        logger.info(f"{mode}. Waiting for Gazebo poses and drive odometry.")

        def update():
            nonlocal start, stop_requested
            stamp, snapshot = poses.latest(max_age=0.20)
            if stamp is None or any(pose is None for pose in snapshot) or len(ready) < len(robots):
                if start is not None:
                    raise RuntimeError("Gazebo pose feed interrupted. Restart from the start cells.")
                return
            now = stamp[0] + stamp[1] * 1e-9
            if start is None:
                start = now
                logger.info("All robots ready.")
            if not options.arm:
                return
            publish(fleet.commands(now - start, snapshot))
            if all(t is not None for t in fleet.arrivals):
                for robot, arrival in zip(robots, fleet.arrivals):
                    logger.info(f"{robot['name']} arrived at {arrival:.2f} s.")
                logger.info(f"Measured makespan: {max(fleet.arrivals):.2f} s.")
                stop_requested = True

        node.create_timer(PERIOD, update)
        executor = cleanup.enter_context(SingleThreadedExecutor())
        executor.add_node(node)
        try:
            while rclpy.ok() and not stop_requested:
                executor.spin_once(timeout_sec=0.1)
        finally:
            if options.arm and rclpy.ok():
                publish([STOP] * len(robots))
                for publisher in publishers:
                    publisher.wait_for_all_acked(Duration(seconds=0.1))


if __name__ == "__main__":
    main()
