"""MoveIt Humble time parameterization; the tracker retains the measured bus lease."""
import math
import numpy as np

from .joint_path import JointPathMotion
from .joint_startup import JointStartup
from .yaw_joint_limiter import joint_step


def trajectory(points, velocity, acceleration):
    from toms_moveit_totg import Trajectory
    axes = len(points[0])
    return Trajectory(points, np.full(axes, velocity), np.full(axes, acceleration), 0.)


class MoveItWaypointMotion(JointStartup):
    """Synchronize the three joints and acknowledge each specified stop from feedback."""
    def step(self, measured, now):
        self.validate(measured)
        if self.done:
            return list(self.waypoints[-1]), True
        target = self.waypoints[self.index]
        if self.started is None:
            self.started = self.previous = now
            self.elapsed = 0.
            distance = np.max(np.abs(np.subtract(target, measured)))
            self.profile = (trajectory([measured, target], self.velocity, self.acceleration)
                            if distance > 1e-7 else None)
            self.duration = max(self.minimum_duration, self.profile.duration) if self.profile else 0.
            if self.duration >= self.timeout:
                raise RuntimeError("MoveIt waypoint exceeds motion timeout")
        if now - self.started > self.timeout:
            raise RuntimeError("MoveIt waypoint arrival timed out")
        self.elapsed += min(.15, max(0., now - self.previous))
        self.previous = now
        terminal = self.elapsed >= self.duration
        command = target if terminal or self.profile is None else self.profile.position(
            self.elapsed * self.profile.duration / self.duration).tolist()
        arrived = terminal and np.max(np.abs(np.subtract(target, measured))) <= self.tolerance
        self.settled = self.settled + 1 if arrived else 0
        if self.settled >= 3:
            self.index += 1
            self.started = None
            self.settled = 0
            self.done = self.index == len(self.waypoints)
        return command, self.done


class MoveItCurveMotion(JointPathMotion):
    """Time an exact, certified Bézier route with MoveIt along its path coordinate."""
    def __init__(self, path, velocity, acceleration, timeout, tolerance, *, split_for_speed=True):
        self.path, self.timeout, self.tolerance = path, timeout, tolerance
        self.started = self.previous = self.stopped_at = None
        self.elapsed = self.fraction = 0.
        self.index = self.settled = 0
        self.rate = 1.
        self.pausing = False
        self.brake = .2 * acceleration / velocity
        self.positions = np.r_[0., np.cumsum(path.intervals)]
        h = path.intervals[:, None, None]
        slopes = 3 * np.diff(path.controls, axis=1) / h
        curves = 2 * np.diff(slopes, axis=1) / h
        # The derivative of a cubic is quadratic; check its extrema as well
        # as its endpoints instead of bounding it by the control handles.
        before, after = curves.transpose(1, 0, 2)
        with np.errstate(divide="ignore", invalid="ignore"):
            u = np.nan_to_num(before / (before - after), nan=0.).clip(0., 1.)
        peak = (1-u)**2 * slopes[:, 0] + 2*u*(1-u) * slopes[:, 1] + u**2 * slopes[:, 2]
        slope_bound = np.maximum.reduce(
            [np.abs(slopes[:, 0]), np.abs(slopes[:, 2]), np.abs(peak)]
        ).max(axis=1)
        curvature_bound = np.abs(curves).max(axis=(1, 2))

        def estimate(first, stop):
            slope = max(1e-9, slope_bound[first:stop].max())
            curvature = max(1e-9, curvature_bound[first:stop].max())
            length = self.positions[stop] - self.positions[first]
            # q_ddot = q''(s) * s_dot² + q'(s) * s_ddot. Keep 20% for pausing.
            choices = []
            for fraction in (.1, .25, .4, .55, .7, .85):
                vmax = min(20., velocity / slope, math.sqrt(.8 * acceleration * fraction / curvature))
                amax = min(200., .8 * acceleration * (1. - fraction) / slope)
                ramp = vmax**2 / amax
                duration = (length / vmax + vmax / amax) if length > ramp else 2 * math.sqrt(length / amax)
                choices.append((duration, length, vmax, amax))
            return min(choices)

        self.parts = []
        ends = []
        first = 0
        for stop in [*getattr(path, "stop_boundaries", ()), len(h)]:
            profile = estimate(first, stop)
            sections = [(first, profile)]
            if split_for_speed and getattr(path, "smooth", False):
                # A short, sharp turn near the start should not set the speed
                # for the whole sweep. Split only where two profiles are faster.
                best = profile[0]
                for split in range(first + 1, stop):
                    left, right = estimate(first, split), estimate(split, stop)
                    if left[0] + right[0] + .1 < best:
                        best = left[0] + right[0] + .1
                        sections = [(first, left), (split, right)]
            for start, (_, length, vmax, amax) in sections:
                plan = trajectory([[0.], [length]], vmax, amax)
                self.parts.append((self.positions[start], plan))
                ends.append((ends[-1] if ends else 0.) + plan.duration)
            first = stop
        self.ends = np.asarray(ends)
        if self.ends[-1] >= timeout:
            raise ValueError("MoveIt curve exceeds motion timeout")

    def _sample_elapsed(self):
        part = int(np.searchsorted(self.ends, self.elapsed, side="right"))
        if part == len(self.parts):
            self.index = len(self.path.intervals)
            self.fraction = 0.
            return self.path.controls[-1, -1]
        offset, profile = self.parts[part]
        local = self.elapsed - (self.ends[part - 1] if part else 0.)
        s = offset + float(profile.position(local)[0])
        self.index = min(len(self.path.intervals)-1, max(0, int(np.searchsorted(self.positions, s, side="right")-1)))
        self.fraction = float(np.clip((s-self.positions[self.index])/self.path.intervals[self.index], 0., 1.))
        return self.path.sample(self.index, self.fraction)


def moveit_tracking_step(previous, velocity, target, yaw, limits, dt, vmax, amax):
    """Retarget from the current command velocity, preserving the coupled yaw limit."""
    q = np.asarray(previous, float)
    delta = np.subtract(target, q)
    distance = float(np.max(np.abs(delta)))
    wanted = np.zeros(3)
    if distance > 1e-7:
        direction = delta / distance
        speed = np.clip(np.dot(velocity, direction) / np.dot(direction, direction), 0., vmax)
        # At this distance on a rest-to-rest profile the old velocity has already
        # been reached. Only the future portion is sent to the bus.
        lead = speed**2 / (2 * amax)
        plan = trajectory([[0.], [lead + distance]], vmax, amax)
        lo, hi = 0., plan.duration
        if lead > 0:
            for _ in range(18):
                mid = (lo + hi) * .5
                if plan.position(mid)[0] < lead:
                    lo = mid
                else:
                    hi = mid
        travelled = plan.position(min(lo + dt, plan.duration))[0] - lead
        wanted = direction * np.clip(travelled, 0., distance) / dt
    return joint_step(q, velocity, target, yaw, limits, dt, vmax, amax, planned_velocity=wanted)
