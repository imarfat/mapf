"""Read the top-level Husky model poses from the warehouse SceneBroadcaster."""

import math
from threading import Lock
from time import monotonic

from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node

POSE_TOPIC = "/world/empty/dynamic_pose/info"


class WorldPoses:
    def __init__(self, robots):
        # Clearpath spawns each top-level model as "<namespace>/robot".
        self.model_names = tuple(f"{robot['namespace'].strip('/')}/robot" for robot in robots)
        self._lock = Lock()
        self._sample = None
        self._node = Node()
        if not self._node.subscribe(Pose_V, POSE_TOPIC, self._receive):
            raise RuntimeError(f"Could not subscribe to Gazebo topic {POSE_TOPIC}")

    def _receive(self, message):
        poses = {}
        for pose in message.pose:
            if pose.name in self.model_names:
                p, q = pose.position, pose.orientation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
                if all(math.isfinite(value) for value in (p.x, p.y, yaw)):
                    poses[pose.name] = (p.x, p.y, yaw)
        stamp = message.header.stamp
        with self._lock:
            self._sample = (monotonic(), (stamp.sec, stamp.nsec), poses)

    def latest(self, max_age=0.5):
        with self._lock:
            sample = self._sample
        if sample is None or monotonic() - sample[0] > max_age:
            return None, (None,) * len(self.model_names)
        _, stamp, poses = sample
        return stamp, tuple(poses.get(name) for name in self.model_names)

    def close(self):
        self._node.unsubscribe(POSE_TOPIC)
