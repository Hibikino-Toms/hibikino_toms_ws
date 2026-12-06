"""A bounded, non-stopping joint path for already planned waypoints."""

import math

import numpy as np


RETRACE_JOIN_TOLERANCE_RAD = 0.003


class JointPath:
    """Cubic segments with shared tangents and a stationary start and end."""

    def __init__(self, start, waypoints, limits, *, smooth=False):
        points = np.asarray([start, *waypoints], dtype=float)
        limits = np.asarray(limits)
        if (len(points) < 2 or points.shape[1:] != (3,)
                or not np.isfinite(points).all()
                or np.any(points < limits[:, 0]) or np.any(points > limits[:, 1])):
            raise ValueError("continuous path requires finite joints within limits")
        # Give short segments a nonzero parameter interval and avoid a single
        # tiny segment setting the speed of the entire route.
        self.intervals = np.sqrt(np.maximum(np.max(np.abs(np.diff(points, axis=0)), axis=1), 0.003))
        self.smooth = smooth
        if smooth:
            # Arc-length-like parameterization avoids artificial curvature at the
            # departure and arrival. The trajectory clock stops at both ends.
            self.intervals = np.maximum(np.linalg.norm(np.diff(points, axis=0), axis=1), 1e-6)
        slopes = np.diff(points, axis=0) / self.intervals[:, None]
        tangents = np.zeros_like(points)
        for i in range(1, len(points) - 1):
            before, after = slopes[i - 1:i + 1]
            if np.dot(before, after) <= 0:
                continue  # A reversal or duplicate point needs a local stop.
            tangent = (before + after) / 2
            # Limit both control handles while keeping the entire tangent
            # direction. In particular, paths with constant total yaw stay so.
            span = np.minimum(np.abs(points[i] - points[i - 1]).max(),
                              np.abs(points[i + 1] - points[i]).max())
            offset = tangent * max(self.intervals[i - 1:i + 1]) / 3
            nonzero = np.abs(offset) > 1e-12
            room = np.minimum(points[i] - limits[:, 0], limits[:, 1] - points[i])
            if nonzero.any():
                scale = min(1., (0.5 if smooth else 0.25) * span / np.max(np.abs(offset)),
                            np.min(room[nonzero] / np.abs(offset[nonzero])))
                tangents[i] = scale * tangent
        if smooth:
            tangents[0], tangents[-1] = slopes[0], slopes[-1]
        handles = self.intervals[:, None] * tangents[:-1] / 3
        outgoing = points[:-1] + handles
        incoming = points[1:] - self.intervals[:, None] * tangents[1:] / 3
        self.controls = np.stack((points[:-1], outgoing, incoming, points[1:]), axis=1)

    def sample(self, index, fraction):
        a, b, c, d = self.controls[index]
        u = fraction
        v = 1. - u
        return v**3 * a + 3 * v*v*u * b + 3 * v*u*u * c + u**3 * d

    def segment_samples(self, index):
        return [self.sample(index, u).tolist() for u in (0., .25, .5, .75, 1.)]

    def reverse_prefix(self, index, fraction):
        """Reverse the exact traveled curve, including part of a segment."""
        if (type(index) is not int or not 0 <= index <= len(self.intervals)
                or not math.isfinite(fraction) or not 0 <= fraction <= 1
                or index == len(self.intervals) and fraction != 0.):
            raise ValueError("invalid continuous path progress")
        controls = list(self.controls[:index])
        intervals = list(self.intervals[:index])
        if fraction > 1e-5:
            a = self.controls[index, 0]
            ab, bc, cd = (1. - fraction) * self.controls[index, :-1] + fraction * self.controls[index, 1:]
            abc = (1. - fraction) * ab + fraction * bc
            controls.append(np.array([a, ab, abc, self.sample(index, fraction)]))
            intervals.append(self.intervals[index] * fraction)
        if not intervals:
            raise ValueError("no continuous path to reverse")
        path = object.__new__(JointPath)
        path.controls = np.asarray(controls)[::-1, ::-1]
        path.intervals = np.asarray(intervals)[::-1]
        return path

    @classmethod
    def join_retraces(cls, legs, limits, *, smooth=False):
        """Join reversed curves with only small connectors at their original joins."""
        curves, intervals, stops = [], [], []
        for points, prefix in legs:
            path = cls(points[0], points[1:], limits, smooth=smooth).reverse_prefix(*prefix)
            start = path.controls[0, 0]
            if curves:
                end = curves[-1][-1]
                gap = float(np.max(np.abs(start - end)))
                if gap > RETRACE_JOIN_TOLERANCE_RAD:
                    raise ValueError("retrace join differs from the saved path")
                stops.append(len(curves))
                if gap > 0.0:
                    # The previous command stopped here and the next curve
                    # started from its measured encoder pose.
                    curves.append([end, end, start, start])
                    intervals.append(math.sqrt(max(gap, RETRACE_JOIN_TOLERANCE_RAD)))
                    stops.append(len(curves))
            curves.extend(path.controls)
            intervals.extend(path.intervals)
        if not 2 <= len(curves) <= 128 or not stops:
            raise ValueError("invalid combined retrace length")
        path = object.__new__(cls)
        path.controls = np.asarray(curves)
        path.intervals = np.asarray(intervals)
        path.stop_boundaries = stops
        return path


def _view_path_timing(slope, curvature, intervals, velocity, acceleration, stop_boundaries=()):
    """Assign a continuous path speed using local Bézier derivative bounds."""
    # Bound each small span independently using the derivative control hulls.
    fractions = np.linspace(0.0, 1.0, 13)[None, :, None]
    low, middle, high = slope.transpose(1, 0, 2)[:, :, None, :]
    derivative = (
        (1 - fractions)**2 * low
        + 2 * fractions * (1 - fractions) * middle
        + fractions**2 * high
    )
    second = (1 - fractions) * curvature[:, :1] + fractions * curvature[:, 1:]
    ds = intervals[:, None] / (fractions.shape[1] - 1)
    handle = derivative[:, :-1] + 0.5 * ds[:, :, None] * second[:, :-1]
    slope_bound = np.maximum(
        np.maximum(np.abs(derivative[:, :-1]), np.abs(derivative[:, 1:])), np.abs(handle)
    ).max(axis=2).ravel()
    curvature_bound = np.maximum(
        np.abs(second[:, :-1]), np.abs(second[:, 1:])
    ).max(axis=2).ravel()
    spans = np.broadcast_to(ds, derivative[:, :-1, 0].shape).ravel()

    # q_ddot = q''(s) * s_dot**2 + q'(s) * s_ddot. Split the nominal
    # acceleration budget between curvature and changing path speed.
    nominal = 0.6 * acceleration
    caps = np.minimum(
        (velocity / np.maximum(slope_bound, 1e-12))**2,
        0.65 * nominal / np.maximum(curvature_bound, 1e-12),
    ).clip(max=20.0**2)  # Same maximum path-parameter rate as the uniform timing.
    speed_sq = np.minimum(np.r_[0.0, caps], np.r_[caps, 0.0])
    for boundary in stop_boundaries:
        speed_sq[boundary * (fractions.shape[1] - 1)] = 0.0
    max_change = 2 * spans * (0.35 * nominal) / np.maximum(slope_bound, 1e-12)
    # The passes propagate the start/end stops and upcoming speed limits.
    for i, change in enumerate(max_change):
        speed_sq[i + 1] = min(speed_sq[i + 1], speed_sq[i] + change)
    for i in range(len(max_change) - 1, -1, -1):
        speed_sq[i] = min(speed_sq[i], speed_sq[i + 1] + max_change[i])

    speed = np.sqrt(speed_sq)
    durations = 2 * spans / (speed[:-1] + speed[1:])
    ends = np.cumsum(durations).reshape(len(intervals), -1)
    return ends, speed


class JointPathMotion:
    """Bounded time execution, with a latched, acceleration-limited pause."""

    def __init__(self, path, velocity, acceleration, timeout, tolerance, *, view_timing=False):
        if not all(math.isfinite(x) and x > 0 for x in
                   (velocity, acceleration, timeout, tolerance)):
            raise ValueError("continuous path timing and tolerance must be positive")
        self.path = path
        self.tolerance = tolerance
        self.timeout = timeout
        # Bézier derivatives lie in their control hulls. Reserve part of the
        # acceleration bound for smoothly reducing the trajectory clock rate.
        h = path.intervals[:, None, None]
        slope = 3 * np.diff(path.controls, axis=1) / h
        curvature = 2 * np.diff(slope, axis=1) / h
        peak_slope = float(np.max(np.abs(slope)))
        stretch = max(0.05, peak_slope / velocity,
                      math.sqrt(float(np.max(np.abs(curvature))) / (0.6 * acceleration)))
        self.ends = np.cumsum(path.intervals * stretch)
        self.view_profile = None
        stop_boundaries = getattr(path, "stop_boundaries", ())
        if view_timing or stop_boundaries:
            ends, speed = _view_path_timing(
                slope, curvature, path.intervals, velocity, acceleration, stop_boundaries,
            )
            if stop_boundaries or ends[-1, -1] < self.ends[-1]:
                self.ends = ends[:, -1]
                self.view_profile = ends, speed
        self.brake = 0.4 * acceleration / velocity
        if self.ends[-1] >= timeout:
            raise ValueError("continuous path exceeds motion timeout at configured speed")
        self.started = None
        self.previous = None
        self.elapsed = 0.
        self.rate = 0. if np.any(path.controls[0, 0] != path.controls[0, 1]) else 1.
        if stop_boundaries:
            # Its timing profile already ramps up from zero path velocity.
            self.rate = 1.0
        self.index = 0  # Number of path waypoints passed by the commanded trajectory.
        self.fraction = 0.
        self.pausing = False
        self.stopped_at = None
        self.settled = 0

    def step(self, measured, now, pause=False):
        if self.started is None:
            self.started = self.previous = now
        if now - self.started > self.timeout:
            raise RuntimeError("continuous joint path arrival timed out")
        self.pausing |= pause
        # A delayed timer must not catch up by jumping the commanded position.
        dt = min(0.15, max(0., now - self.previous))
        self.previous = now
        target_rate = 0. if self.pausing else 1.
        ramp_time = min(dt, abs(target_rate - self.rate) / self.brake)
        new_rate = float(np.clip(self.rate + math.copysign(self.brake * ramp_time,
                                                        target_rate - self.rate), 0., 1.))
        if abs(new_rate - target_rate) < 1e-12:
            new_rate = target_rate
        advance = ramp_time * (self.rate + new_rate) / 2 + (dt - ramp_time) * new_rate
        self.elapsed = min(self.ends[-1], self.elapsed + advance)
        self.rate = new_rate
        q = self._sample_elapsed()
        terminal = self.index == len(self.path.intervals) or self.pausing and self.rate == 0.
        if terminal and self.stopped_at is None:
            self.stopped_at = now
        at_target = terminal and np.max(np.abs(q - measured)) <= self.tolerance
        self.settled = self.settled + 1 if at_target else 0
        return q.tolist(), self.settled >= 3

    def _sample_elapsed(self):
        self.index = int(np.searchsorted(self.ends, self.elapsed, side="right"))
        if self.index == len(self.ends):
            self.fraction = 0.
            q = self.path.controls[-1, -1]
        else:
            start = self.ends[self.index - 1] if self.index else 0.
            if self.view_profile is None:
                self.fraction = (self.elapsed - start) / (self.ends[self.index] - start)
            else:
                ends, speed = self.view_profile
                local_ends = ends[self.index]
                sub = int(np.searchsorted(local_ends, self.elapsed, side="right"))
                offset = self.index * len(local_ends) + sub
                t0 = local_ends[sub - 1] if sub else start
                dt = self.elapsed - t0
                duration = local_ends[sub] - t0
                # The squared path speed is linear in distance, so the
                # acceleration in path coordinates is constant on this span.
                start_speed, end_speed = speed[offset:offset + 2]
                travel = dt * (start_speed + 0.5 * (end_speed - start_speed) * dt / duration)
                self.fraction = sub / len(local_ends) + travel / self.path.intervals[self.index]
            q = self.path.sample(self.index, self.fraction)
        return q
