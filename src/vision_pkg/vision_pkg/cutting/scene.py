"""Runs on the camera thread; publishes bounded evidence and permitted steps."""
import math
import cv2
import numpy as np
from .geometry import camera_transform, transform, sphere_clear, project, deproject
from .perception import FruitLock, branch_path, metric_branch, TemporalCandidate
from .config import validate


class CutScene:
    def __init__(self, root):
        self.root = root
        self.cfg = root['cutting']
        self.cal = validate(root)
        p = self.cfg['perception']
        self.lock = FruitLock(p)
        self.temporal = TemporalCandidate(p['stable_frames'], p['stable_position_m'])
        self.last = {}
        self.intent = {}
        self.authorized = None
        self.separation_frames = 0

    def select(self, detections, stamp):
        return self.lock.select(detections, stamp)

    def evaluate(self, detections, selected, depth, intr, pose, stamp, ee, fresh):
        cfg, p, m = self.cfg, self.cfg['perception'], self.cfg['motion']
        out = dict(schema='pedicel_scene/v1', stamp=stamp, epoch=self.lock.epoch,
                   target_id=self.lock.ident if self.lock.track is not None else None,
                   target_visible=selected is not None, pose=pose, candidate=None,
                   action=None, reason=self.lock.reason, calibration_missing=self.cal.missing(),
                   blade_closed=False, pedicel_severed=None, fruit_fallen=None)
        self.last = out
        if not fresh:
            self.separation_frames = 0
            self.temporal.update(None, stamp, None)
            out['reason'] = 'stale_image_pose_or_ee'
            return out
        if selected is None:
            self.separation_frames = 0
            self.temporal.update(None, stamp, None)
            return out
        out['fruit_center'] = list(map(float, selected['center']))
        out['fruit_bbox'] = list(map(float, selected['box']))
        if self.intent.get('phase') in ('INITIALIZING', 'WAIT_ARM', 'APPROACH'):
            out['reason'] = 'cluster_approach_target_locked'
            return out
        if depth is None:
            self.separation_frames = 0
            self.temporal.update(None, stamp, None)
            out['reason'] = 'depth_required_for_cutting'
            return out
        shape = depth.shape
        stem = np.zeros(shape, bool)
        main = np.zeros(shape, bool)
        fruits = []
        for d in detections:
            mask = d['mask']
            if mask is None or mask.shape != shape:
                continue
            name = d['class_name'].lower()
            # Low confidence non-target objects still count as obstacles in depth.
            if name == 'tomato':
                fruits.append(mask)
            elif name == 'peduncle' and d['confidence'] >= p['confidence']:
                stem |= mask
            elif name == 'main-stem':
                main |= mask
        if not self.cal.missing() and ee is not None and pose is not None:
            self._retreat_and_view(out, depth, intr, pose, ee)
            self._verify(out, stem, selected['mask'], depth, intr, pose)
        path, reason = branch_path(stem, fruits, selected['mask'], main, p)
        out['branch_pixels'] = None if path is None else path.tolist()
        retained = self.cal.cfg['retained_pedicel_m']
        if path is None or retained is None:
            out['reason'] = reason if path is None else 'retained_pedicel_length_unconfigured'
            self.temporal.update(None, stamp, None)
            return out
        candidate, reason = metric_branch(path, depth, stem, intr, p, retained)
        if candidate is None:
            out['reason'] = reason
            self.temporal.update(None, stamp, None)
            return out
        if pose is None:
            out.update(candidate=candidate, reason='camera_candidate_only_no_arm_pose')
            return out
        t = camera_transform(pose, self.root['target'])
        candidate['point_base'] = transform(t, candidate['point_camera']).tolist()
        out['candidate'] = candidate
        token = (self.lock.epoch, self.lock.ident)
        stable = self.temporal.update(candidate, stamp, token)
        out['stable'] = stable
        out['reason'] = 'candidate_stabilizing' if not stable else 'candidate_ready'
        if not stable or self.cal.missing():
            return out
        self.cal.require_motion()
        if ee is None:
            out['reason'] = 'ee_feedback_missing'
            return out
        yaw_goal = math.radians(self.root['target']['goal_yaw_deg'])
        if abs((pose[3]-yaw_goal+math.pi) % (2*math.pi)-math.pi) > m['yaw_tolerance_rad']:
            out['reason'] = 'fixed_yaw_not_within_cutting_tolerance'
            return out
        if abs(ee['pot1']-self.cal.cfg['roll_reference_count']) > m['roll_tolerance_counts']:
            out['reason'] = 'roll_not_at_calibrated_reference'
            return out
        extension = self.cal.extension(ee['enc4'])
        if extension < -.001 or extension > m['max_insertion_m']+.0024:
            out['reason'] = 'rail_outside_cutting_envelope'
            return out
        point = np.array(candidate['point_camera'])
        tangent = np.array(candidate['tangent_camera'])
        if abs(np.dot(tangent, self.cal.cfg['stem_axis_optical'])) < math.cos(math.radians(m['max_stem_angle_deg'])):
            out['reason'] = 'stem_orientation_unreachable_with_fixed_roll_yaw'
            return out
        opening = self.cal.offset+self.cal.axis*extension
        delta = point-opening
        along = float(np.dot(delta, self.cal.axis))
        lateral = delta-along*self.cal.axis
        out.update(opening_camera=opening.tolist(), error_camera_m=delta.tolist(),
                   extension_m=extension)
        uncertainty = self.cal.cfg['position_uncertainty_m']
        uv = np.rint(project(point, intr)).astype(int)
        out['cut_pixel'] = uv.tolist()
        half = np.array(self.cal.cfg['opening_half_size_m'])-uncertainty
        if (extension >= .001 and np.all(abs(delta) <= half)
                and np.linalg.norm(lateral) <= m['align_tolerance_m']
                and abs(along) <= m['align_tolerance_m']):
            # Only the supported terminal branch INSIDE the opening may occupy
            # the closing volume. Compute this mask only when close is possible.
            allowed = np.zeros(shape, np.uint8)
            cv2.polylines(allowed, [np.asarray(candidate['path_pixels'], np.int32)], False, 1, 5)
            allowed = (allowed > 0) & stem & ~main
            for mask in fruits:
                allowed &= ~mask
            for v, u in np.argwhere(allowed):
                d = depth[v, u]
                if not np.isfinite(d) or d <= 0 or np.any(abs(deproject([u, v], d, intr)-opening) > half):
                    allowed[v, u] = False
            for sphere in self.cal.cfg['body_spheres_m']:
                ok, reason = sphere_clear(depth, intr, opening+np.array(sphere[:3]), sphere[3], margin=uncertainty)
                if not ok:
                    out['reason'] = 'open_body_'+reason
                    return out
            for sphere in self.cal.cfg['closed_spheres_m']:
                ok, reason = sphere_clear(depth, intr, opening+np.array(sphere[:3]), sphere[3], allowed, uncertainty)
                if not ok:
                    out['reason'] = 'closing_'+reason
                    return out
            out['action'] = dict(kind='close', target=None)
            out['reason'] = 'close_permitted_visible_target_branch_only'
            if self.intent.get('phase') not in ('CLOSING', 'VERIFY', 'RETREAT', 'RETRACTING', 'OPENING'):
                self.authorized = dict(point=np.array(candidate['point_base']),
                    tangent=t[:3, :3] @ tangent, target_id=self.lock.ident, stamp=stamp)
            return out
        if extension > .001 and np.linalg.norm(lateral) > m['align_tolerance_m']:
            out['reason'] = 'target_moved_during_insertion'
            return out
        # At rail home, align the arm to a measured standoff, then use only rail.
        desired_delta = lateral + self.cal.axis*(along-m['entry_standoff_m'])
        if extension <= .001 and np.linalg.norm(desired_delta) > m['align_tolerance_m']:
            base_delta = t[:3, :3] @ desired_delta
            if abs(base_delta[2]) > m['z_tolerance_m']:
                step = np.array([0., 0., np.clip(base_delta[2], -m['align_step_m'], m['align_step_m'])])
                kind = 'z'
            else:
                step = np.r_[base_delta[:2], 0.]
                step *= min(1., m['align_step_m']/max(np.linalg.norm(step), 1e-9))
                kind = 'xy'
            camera_step = t[:3, :3].T @ step
            action = dict(kind=kind, pose=(np.asarray(pose)+np.r_[step, 0.]).tolist())
            action['pose'][3] = yaw_goal
        else:
            advance = min(along, m['insertion_step_m'])
            if advance <= 0 or extension+advance > m['max_insertion_m']:
                out['reason'] = 'required_insertion_outside_task_limit'
                return out
            target_count = self.cal.encoder(extension+advance)
            if target_count == ee['enc4']:
                out['reason'] = 'rail_resolution_insufficient_for_cut'
                return out
            camera_step = self.cal.axis*(self.cal.extension(target_count)-extension)
            action = dict(kind='rail', target=target_count)
        for amount in np.linspace(0, 1, 5):
            for sphere in self.cal.cfg['body_spheres_m']:
                ok, reason = sphere_clear(depth, intr, opening+amount*camera_step+np.array(sphere[:3]),
                    sphere[3], margin=uncertainty+m['max_joint_path_deviation_m'])
                if not ok:
                    out['reason'] = reason
                    return out
        out['action'] = action
        out['reason'] = 'observed_open_tool_sweep_clear'
        return out

    def _retreat_and_view(self, out, depth, intr, pose, ee):
        m = self.cfg['motion']
        extension = self.cal.extension(ee['enc4'])
        opening = self.cal.offset + self.cal.axis*extension
        uncertainty = self.cal.cfg['position_uncertainty_m']
        def clear(step, spheres):
            for u in np.linspace(0, 1, max(5, int(np.linalg.norm(step)/.001)+1)):
                for s in spheres:
                    ok, reason = sphere_clear(depth, intr, opening+u*step+np.array(s[:3]),
                                         s[3], margin=uncertainty+m['max_joint_path_deviation_m'])
                    if not ok:
                        out['sweep_rejection'] = reason
                        return False
            return True
        # Retreat is separately checked with CLOSED tool dimensions; opening
        # the blades among fruit is never used as an escape maneuver.
        if 0 <= extension <= m['max_insertion_m']+.0024:
            spheres = self.cal.cfg['body_spheres_m']+self.cal.cfg['closed_spheres_m']
            if clear(-self.cal.axis*extension, spheres):
                out['retreat'] = dict(target=self.cal.cfg['rail_home_count'])
        if extension <= .001:
            t = camera_transform(pose, self.root['target'])
            active_goal = self.intent.get('arm_pose')
            if active_goal is not None:
                base_delta = np.asarray(active_goal[:3])-pose[:3]
                if np.linalg.norm(base_delta) <= m['align_step_m']+.001:
                    out['active_motion_clear'] = clear(t[:3, :3].T @ base_delta, self.cal.cfg['body_spheres_m'])
                    out['active_command_id'] = self.intent.get('arm_id')
            index = int(self.intent.get('view_index', 0))
            views = m['reobserve_offsets_camera_m']
            if 0 <= index < min(len(views), m['max_reobservations']):
                step = np.asarray(views[index], float)
                # Each command is still bounded by the arm adapter's step cap.
                step *= min(1., m['align_step_m']/max(np.linalg.norm(step), 1e-9))
                base_step = t[:3, :3] @ step
                if abs(base_step[2]) < 1e-6 and clear(step, self.cal.cfg['body_spheres_m']):
                    out['reobserve'] = dict(kind='xy', pose=(np.array(pose)+np.r_[base_step, 0.]).tolist())

    def _verify(self, out, stem, fruit, depth, intr, pose):
        """Conservative visual evidence, not a force/cut sensor.

        Two visible stem components on opposite sides of the previous cut and
        valid farther background in their gap are required. Absence alone is
        insufficient. The distal component must still meet the locked fruit.
        """
        if self.authorized is None or self.intent.get('phase') not in ('VERIFY', 'RETREAT', 'RETRACTING', 'OPENING', 'RESULT_OBSERVE'):
            return
        a = self.authorized
        if a['target_id'] != self.lock.ident:
            return
        t = camera_transform(pose, self.root['target'])
        pc = transform(np.linalg.inv(t), a['point'])
        direction = t[:3, :3].T @ a['tangent']
        fx, fy, cx, cy = intr
        probe = self.cfg['perception']['verification_probe_m']
        probes = [pc+direction*s for s in (-probe, probe)]
        if any(not np.isfinite(q).all() or q[2] <= 0 for q in [pc, *probes]):
            self.separation_frames = 0
            return
        uvs = [np.rint(project(q, intr)).astype(int) for q in probes]
        uv = np.rint(project(pc, intr)).astype(int)
        h, w = stem.shape
        if any(not (3 <= p[0] < w-3 and 3 <= p[1] < h-3) for p in [uv, *uvs]):
            self.separation_frames = 0
            return
        _, labels = cv2.connectedComponents(stem.astype('uint8'))
        ids = []
        endpoint_depth_ok = True
        for (u, v), expected in zip(uvs, probes):
            region = labels[v-2:v+3, u-2:u+3]
            values = region[region > 0]
            ids.append(None if values.size < 3 else int(np.bincount(values).argmax()))
            measured = depth[v-2:v+3, u-2:u+3][region == ids[-1]] if ids[-1] else np.array([])
            valid = measured[np.isfinite(measured) & (measured > 0)]
            endpoint_depth_ok &= (len(valid) >= 3 and
                abs(float(np.median(valid))-expected[2]) <=
                self.cfg['perception']['depth_spread_m']+self.cal.cfg['position_uncertainty_m'])
        u, v = uv
        half_gap = int(self.cfg['perception']['severed_gap_px'])//2
        if not (half_gap <= u < w-half_gap and half_gap <= v < h-half_gap):
            self.separation_frames = 0
            return
        area = np.s_[v-half_gap:v+half_gap+1, u-half_gap:u+half_gap+1]
        gap = depth[area]
        clearance = self.cfg['perception']['verification_background_clearance_m']
        clear_gap = not np.any(stem[area]) and np.all(np.isfinite(gap) & (gap > pc[2]+clearance))
        distal_meets_fruit = False
        if ids[0] is not None:
            distal_meets_fruit = bool(np.any(cv2.dilate((labels == ids[0]).astype('uint8'),
                np.ones((7, 7), np.uint8)) & fruit.astype('uint8')))
        evidence = ids[0] is not None and ids[1] is not None and ids[0] != ids[1] and clear_gap and distal_meets_fruit and endpoint_depth_ok
        self.separation_frames = self.separation_frames+1 if evidence else 0
        out['separation_evidence_frames'] = self.separation_frames
        if self.separation_frames >= self.cfg['perception']['verification_frames']:
            out['pedicel_severed'] = True
            out['severance_evidence'] = 'two_visible_components_and_background_gap_at_previous_cut'

    def draw(self, image):
        out = self.last
        cv2.putText(image, 'CUT: '+str(out.get('reason', 'click a fruit'))[:75],
                    (8, image.shape[0]-12), cv2.FONT_HERSHEY_SIMPLEX, .45, (255, 255, 0), 1)
        candidate = out.get('candidate')
        if candidate:
            cv2.polylines(image, [np.asarray(candidate['path_pixels'], np.int32)], False, (255, 0, 255), 2)
        elif out.get('branch_pixels'):
            cv2.polylines(image, [np.asarray(out['branch_pixels'], np.int32)], False, (255, 0, 255), 2)
        if 'cut_pixel' in out:
            cv2.drawMarker(image, tuple(out['cut_pixel']), (0, 255, 255), cv2.MARKER_CROSS, 14, 2)
