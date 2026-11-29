"""Recent robot poses by time, so a camera frame is projected with the pose at its CAPTURE time (INC-2026-11-29-04).

The Gazebo backend used to stamp a belly-camera frame when it arrived and project it with the pose of the control step
that processed it. Right after "fly to" the body still moves 0.1-0.3 m/s and pitches, so the newer pose shifted the box
estimate by ~1 cm per 30 ms of lag: the camera-guided landings were 12.2 / 32.4 / 19.2 mm off while the same frames with
capture-time poses give 0.7-3 mm (replay of the vision dev runs 2026-11-29). ROS-free; used by ros_robot.RosSession and
by the offline NumpyRobot's simulated camera latency.
"""
from __future__ import annotations

import bisect
import math
from collections import deque


def _lerp_angle(a, b, f):
    d = (b - a + math.pi) % (2 * math.pi) - math.pi
    return a + f * d


class PoseBuffer:
    def __init__(self, horizon_s: float = 2.0, tol_s: float = 0.02):
        """horizon_s: how much history is kept. tol_s: a stamp up to this much newer than the last pose (odometry and
        camera are separate topics) is still answered with the last pose; older than the buffer -> None."""
        self.horizon_s, self.tol_s = horizon_s, tol_s
        self._t: deque = deque()
        self._p: deque = deque()

    def add(self, t: float, xyz, rpy):
        if self._t and t <= self._t[-1]:
            if t < self._t[-1] - 1e-9:          # time went backwards (world reset): start over
                self._t.clear()
                self._p.clear()
            else:
                return
        self._t.append(float(t))
        self._p.append((tuple(map(float, xyz)), tuple(map(float, rpy))))
        while self._t and self._t[0] < t - self.horizon_s:
            self._t.popleft()
            self._p.popleft()

    def __len__(self):
        return len(self._t)

    def at(self, t: float):
        """(xyz, rpy) at time t, linearly interpolated (angles on the circle), or None if t is outside the buffer."""
        if not self._t:
            return None
        ts = self._t
        if t > ts[-1]:
            return self._p[-1] if t - ts[-1] <= self.tol_s else None
        if t < ts[0]:
            return None
        k = bisect.bisect_left(ts, t)
        if ts[k] == t or k == 0:
            return self._p[k]
        t0, t1 = ts[k - 1], ts[k]
        f = (t - t0) / (t1 - t0)
        (p0, r0), (p1, r1) = self._p[k - 1], self._p[k]
        return (tuple(a + f * (b - a) for a, b in zip(p0, p1)), tuple(_lerp_angle(a, b, f) for a, b in zip(r0, r1)))
