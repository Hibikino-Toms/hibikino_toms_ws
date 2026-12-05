"""Planar fingertip kinematics shared by planning and manual tuning."""

import math


class FingerTipKinematics:
    def __init__(self, length_m, lateral_offset_m, straight_gap_m):
        if (not math.isfinite(length_m) or length_m <= 0
                or not math.isfinite(lateral_offset_m) or abs(lateral_offset_m) >= length_m):
            raise ValueError("finger tip lateral offset must be smaller than the horn-to-tip length")
        if not math.isfinite(straight_gap_m) or straight_gap_m <= 0:
            raise ValueError("straight fingertip gap must be finite and positive")
        self.lateral_offset_m = lateral_offset_m
        self.forward_m = math.sqrt(length_m**2 - lateral_offset_m**2)
        self.straight_gap_m = straight_gap_m

    @staticmethod
    def opening_angles(right_deg, left_deg):
        return math.radians(180.0 - right_deg), math.radians(left_deg - 180.0)

    def displacement(self, opening_rad):
        """Return the outward and forward coordinates relative to one horn."""
        c, s = math.cos(opening_rad), math.sin(opening_rad)
        return (
            self.lateral_offset_m * c + self.forward_m * s,
            self.forward_m * c - self.lateral_offset_m * s,
        )

    def gap(self, right_deg, left_deg):
        # Use the measured straight opening as the reference for the width.
        right, left = self.opening_angles(right_deg, left_deg)
        return self.straight_gap_m + sum(
            self.displacement(angle)[0] - self.lateral_offset_m
            for angle in (right, left)
        )
