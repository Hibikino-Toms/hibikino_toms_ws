"""Recreate exact RealSense distortion, cached across frame bundles."""
from functools import lru_cache


@lru_cache(maxsize=4)
def camera_model(width,height,intrinsics,model,coeffs):
    import pyrealsense2 as rs
    from vision_pkg.cutting.camera import CameraModel
    c=rs.intrinsics();c.width=width;c.height=height
    c.fx,c.fy,c.ppx,c.ppy=intrinsics
    c.model=getattr(rs.distortion,model.split('.')[-1]);c.coeffs=list(coeffs)
    return CameraModel(c)


def from_packet(info,packet):
    return camera_model(info.width,info.height,(info.k[0],info.k[4],info.k[2],info.k[5]),
                        packet['distortion']['model'],tuple(packet['distortion']['coeffs']))
