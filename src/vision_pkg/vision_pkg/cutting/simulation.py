"""Explicit synthetic five-fruit scene, projected from a fixed world arrangement.

No fabricated detections/feedback are used when synthetic_camera=false.
"""
import cv2
import numpy as np
from .geometry import camera_transform, transform, project


class SyntheticCluster:
    def __init__(self, root):
        self.root = root
        self.world = None

    def frame(self, pose, intr, stamp, width, height, count=5, severed_at=None):
        t = camera_transform(pose, self.root['target'])
        if self.world is None:
            # 40mm fruits touch in a row; target fruit is slightly in front.
            centers = [[0., 0., .150], [-.042, .009, .165], [.042, .009, .165],
                       [-.023, .051, .170], [.023, .051, .170]][:count]
            self.world = [(transform(t, p), transform(t, np.array(p)+[0., -.020, 0.]),
                           transform(t, np.array(p)+[0., -.065, 0.])) for p in centers]
        camera_from_base = np.linalg.inv(t)
        image = np.full((height, width, 3), 70, np.uint8)
        depth = np.full((height, width), 10000, np.uint16)  # known 1m background
        detections = []
        for center, bottom, top in self.world:
            pc = transform(camera_from_base, center)
            a, b = transform(camera_from_base, bottom), transform(camera_from_base, top)
            if pc[2] <= 0:
                continue
            uv = np.rint(project(pc, intr)).astype(int)
            radius = int(intr[0]*.020/pc[2])
            mask = np.zeros((height, width), np.uint8)
            cv2.circle(mask, tuple(uv), radius, 1, -1)
            if not mask.any():
                continue
            yy, xx = np.nonzero(mask)
            detections.append(dict(class_name='tomato', mask=mask.astype(bool),
                center=np.array([xx.mean(), yy.mean()]), center_source='mask', confidence=.99,
                box=[int(xx.min()), int(yy.min()), int(xx.max()+1), int(yy.max()+1)]))
            depth[mask > 0] = int(pc[2]*10000)
            image[mask > 0] = [0, 0, 220]
            stem = np.zeros_like(mask)
            cv2.line(stem, tuple(np.rint(project(a, intr)).astype(int)),
                     tuple(np.rint(project(b, intr)).astype(int)), 1, 4)
            stem[mask > 0] = 0
            # Explicit TEST event, injected only after simulated blade completion.
            # The real-camera branch never calls this renderer.
            if severed_at is not None:
                cut = transform(camera_from_base, severed_at)
                if cut[2] > 0:
                    cuv = np.rint(project(cut, intr)).astype(int)
                    half_gap = max(3, int(intr[1]*.0075/cut[2]))
                    cv2.rectangle(stem, (int(cuv[0])-8, int(cuv[1])-half_gap),
                                  (int(cuv[0])+8, int(cuv[1])+half_gap), 0, -1)
            sy, sx = np.nonzero(stem)
            if len(sx):
                detections.append(dict(class_name='peduncLe', mask=stem.astype(bool),
                    center=np.array([sx.mean(), sy.mean()]), center_source='mask', confidence=.99,
                    box=[int(sx.min()), int(sy.min()), int(sx.max()+1), int(sy.max()+1)]))
                depth[stem > 0] = int(pc[2]*10000)
                image[stem > 0] = [0, 180, 0]
        return image, depth, detections, stamp
