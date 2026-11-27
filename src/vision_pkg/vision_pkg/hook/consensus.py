"""Independent exposures in a stationary, bounded observation window."""
import copy
import numpy as np


class AimWindow:
    def __init__(self, cfg, started):
        self.cfg, self.started = cfg, started
        self.samples = []
        self.last_stamp = -float('inf')
        self.fruit_id = None
        self.last_seen = None

    def add(self, result, now):
        if now-self.started > self.cfg['capture_sec']:
            return
        stamp = result['stamp']
        if stamp-self.last_stamp < self.cfg['sample_interval_sec']:
            return
        choices = result.get('candidates', [])
        if not choices or result.get('selected_fruit_id') is None:
            return
        if self.fruit_id is not None and result['selected_fruit_id'] != self.fruit_id:
            return
        c = choices[0]  # Three directions from one exposure count as ONE sample.
        if not np.isfinite(c['contact_m']).all():
            return
        self.fruit_id = result['selected_fruit_id']
        self.last_stamp = stamp
        self.last_seen = now
        self.samples.append(dict(stamp=stamp, frame_id=result['frame_id'],
            fruit_id=self.fruit_id, candidate=copy.deepcopy(c)))

    def finish(self, now=None):
        count = len(self.samples)
        result = dict(accepted=False, count=count, inliers=0, reason='not_enough_candidates')
        if now is not None and (self.last_seen is None or now-self.last_seen > .65):
            return dict(result,reason='no_fresh_aim_at_end_of_capture')
        if count < self.cfg['minimum_samples']:
            return result
        if len({s['frame_id'] for s in self.samples}) != 1:
            return dict(result, reason='mixed_coordinate_frames')
        p = np.array([s['candidate']['contact_m'] for s in self.samples])
        distances = np.linalg.norm(p[:, None]-p[None, :], axis=2)
        groups = distances <= self.cfg['consensus_radius_m']
        totals=groups.sum(axis=1)
        tied=np.flatnonzero(totals==totals.max())
        best=int(min(tied,key=lambda i:distances[i,groups[i]].sum()))
        mask = groups[best]
        n = int(mask.sum())
        result.update(inliers=n, fraction=n/count,
                      max_radius_m=float(distances[best, mask].max()))
        if n < self.cfg['minimum_samples'] or n/count < self.cfg['minimum_fraction']:
            return dict(result, reason='aim_not_spatially_consistent')
        # Adopt the measured centre of the densest group. Moving this centre
        # to a new average could violate the just-checked radius bound.
        result.update(accepted=True, reason='spatial_consensus_observation_only',
            sample=copy.deepcopy(self.samples[best]), motion_permitted=False)
        return result
