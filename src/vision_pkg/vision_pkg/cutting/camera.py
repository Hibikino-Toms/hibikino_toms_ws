"""Use RealSense's calibrated deprojection, including inverse Brown distortion."""
import numpy as np
import pyrealsense2 as rs


class CameraModel(list):
    def __init__(self, intrinsics):
        super().__init__([intrinsics.fx, intrinsics.fy, intrinsics.ppx, intrinsics.ppy])
        self.intrinsics = intrinsics
        self.rays = {}
        self.pinhole = intrinsics.model == rs.distortion.none or not any(intrinsics.coeffs)
        self.projection_margin_px = 0.
        # Conservative ray-bound for projected sphere rectangles. No pinhole
        # assumption is made silently for distorted D405 color frames.
        h, w = intrinsics.height, intrinsics.width
        errors = []
        for v in np.linspace(0, h-1, 25):
            for u in np.linspace(0, w-1, 33):
                p = self.deproject([u, v], 1.)
                errors.append(abs(np.array([p[0]*self[0]+self[2], p[1]*self[1]+self[3]])-[u, v]))
        self.projection_margin_px = float(np.max(errors))+2.

    def deproject(self, uv, depth):
        return self._ray(float(uv[0]), float(uv[1]))*float(depth)

    def _ray(self, u, v):
        key = (u, v)
        if key not in self.rays:
            if len(self.rays) >= 8192:
                self.rays.clear()
            self.rays[key] = np.array(rs.rs2_deproject_pixel_to_point(self.intrinsics, [u, v], 1.))
        return self.rays[key]

    def project(self, point):
        # Invert SDK deprojection numerically; SDK forward projection does not
        # support inverse_brown_conrady in all librealsense versions.
        ray = np.asarray(point[:2])/point[2]
        uv = ray*np.array(self[:2])+self[2:]
        if self.pinhole:
            return uv
        for _ in range(8):
            residual = self.deproject(uv, 1.)[:2]-ray
            if np.linalg.norm(residual*np.array(self[:2])) < .01:
                break
            jac = np.column_stack([(self.deproject(uv+delta, 1.)[:2]-self.deproject(uv, 1.)[:2])/.1
                                   for delta in ([.1, 0.], [0., .1])])
            uv -= np.linalg.solve(jac, residual)
        return uv
