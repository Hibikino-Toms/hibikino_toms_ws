"""Color-based tomato ripeness from aligned segmentation masks."""

import math

import cv2
import numpy as np


def ripeness_config_for(tracking, camera):
    """Use the common color settings and allow a dedicated scout profile."""
    common = tracking.get('ripeness', {})
    override = tracking.get('d435_ripeness', {}) if camera == 'd435' else {}
    if not isinstance(common, dict) or not isinstance(override, dict):
        raise ValueError('ripeness and d435_ripeness must be mappings')
    return {**common, **override}


class RealtimeRipeness:
    """Visible-surface red fraction; independent of the legacy ripeness judge."""
    def __init__(self, cfg):
        if not isinstance(cfg, dict):
            raise ValueError('ripeness must be a mapping')
        self.enabled = cfg.get('enabled', True)
        if type(self.enabled) is not bool:
            raise ValueError('ripeness.enabled must be true or false')

        def fraction(name, default):
            raw = cfg.get(name, default)
            value = float(raw)
            if isinstance(raw, bool) or not math.isfinite(value) or not 0 <= value <= 1:
                raise ValueError(f'ripeness.{name} must be finite within 0..1')
            return value

        def integer(name, default, low, high):
            value = cfg.get(name, default)
            if type(value) is not int or not low <= value <= high:
                raise ValueError(f'ripeness.{name} must be an integer within {low}..{high}')
            return value

        self.threshold = fraction('ripe_threshold', .60)
        self.margin = fraction('uncertainty_margin', .05)
        if self.margin > min(self.threshold, 1-self.threshold):
            raise ValueError('ripeness threshold +/- uncertainty_margin must stay within 0..1')
        self.hue_low_max = integer('hue_low_max', 10, 0, 178)
        self.hue_high_min = integer('hue_high_min', 170, 1, 179)
        if self.hue_low_max >= self.hue_high_min:
            raise ValueError('ripeness red hue bands must not overlap')
        self.min_saturation = integer('min_saturation', 60, 1, 255)
        self.min_value = integer('min_value', 40, 1, 255)
        self.min_mask_pixels = integer('min_mask_pixels', 200, 1, 100000000)
        self.min_valid_pixels = integer('min_valid_pixels', 100, 1, 100000000)
        self.min_valid_fraction = fraction('min_valid_fraction', .50)
        erosion = integer('mask_erode_px', 1, 0, 10)
        self.kernel = np.ones((2*erosion+1, 2*erosion+1), np.uint8) if erosion else None

        calyx = cfg.get('calyx_filter', {})
        if not isinstance(calyx, dict) or type(calyx.get('enabled', False)) is not bool:
            raise ValueError('ripeness.calyx_filter must be a mapping with a boolean enabled')
        self.calyx_enabled = calyx.get('enabled', False)
        self.component_diagnostics = calyx.get('component_diagnostics', False)
        if type(self.component_diagnostics) is not bool:
            raise ValueError('ripeness.calyx_filter.component_diagnostics must be boolean')

        def calyx_integer(name, default, low, high):
            value = calyx.get(name, default)
            if type(value) is not int or not low <= value <= high:
                raise ValueError(f'ripeness.calyx_filter.{name} must be an integer within {low}..{high}')
            return value

        def calyx_number(name, default, maximum=math.inf):
            raw = calyx.get(name, default)
            value = float(raw)
            if isinstance(raw, bool) or not math.isfinite(value) or not 0 < value <= maximum:
                raise ValueError(f'invalid ripeness.calyx_filter.{name}: {raw!r}')
            return value

        self.calyx_min_diameter_px = calyx_number('min_fruit_diameter_px', 24)
        self.calyx_max_area_fraction = calyx_number('max_area_fraction', .12, 1.)
        if self.calyx_max_area_fraction >= 1:
            raise ValueError('ripeness.calyx_filter.max_area_fraction must be below 1')
        low = calyx_integer('green_hue_low', 35, 0, 178)
        high = calyx_integer('green_hue_high', 95, 1, 179)
        if low >= high:
            raise ValueError('ripeness.calyx_filter green hue range must be increasing')
        saturation = calyx_integer('green_min_saturation', self.min_saturation, 0, 255)
        value = calyx_integer('green_min_value', self.min_value, 0, 255)
        self.calyx_green_lower = (low, saturation, value)
        self.calyx_green_upper = (high, 255, 255)
        self.calyx_min_component_area_px = calyx_integer('min_component_area_px', 6, 1, 100000000)
        self.calyx_min_component_area_fraction = calyx_number('min_component_area_fraction', .006, 1.)
        self.calyx_max_component_extent_fraction = calyx_number('max_component_extent_fraction', .52, 1.)
        self.calyx_max_width_fraction = calyx_number('max_width_fraction', .22, 1.)
        self.calyx_root_edge_distance_px = calyx_number('root_edge_distance_px', 1.5)
        self.calyx_edge_contact_distance_px = calyx_number('edge_contact_distance_px', self.calyx_root_edge_distance_px)
        self.calyx_min_root_depth_fraction = calyx_number('min_root_depth_fraction', .10, 1.)
        self.calyx_min_root_aspect_ratio = calyx_number('min_root_aspect_ratio', 1.8)
        self.calyx_max_root_edge_fraction = calyx_number('max_root_edge_fraction', .25, 1.)
        radius = calyx_integer('stem_connection_radius_px', 2, 0, 50)
        self.calyx_stem_kernel = np.ones((2 * radius + 1, 2 * radius + 1), np.uint8)

    def _calyx_mask(self, roi, mask, fruit_area, red_hue, stem_nearby, origin, diagnostics):
        diameter = 2 * math.sqrt(fruit_area / math.pi)
        if diameter < self.calyx_min_diameter_px:
            if diagnostics is not None:
                diagnostics['state'] = 'fruit_too_small'
            return None
        max_area = self.calyx_max_area_fraction * fruit_area
        min_area = max(self.calyx_min_component_area_px, self.calyx_min_component_area_fraction * fruit_area)
        green = cv2.inRange(roi, self.calyx_green_lower, self.calyx_green_upper)
        green[(mask == 0) | red_hue] = 0
        count, labels, stats, _ = cv2.connectedComponentsWithStats(green)
        _, _, widths, heights, areas = stats.T
        extent = np.maximum(widths, heights)
        area_ok = (areas >= min_area) & (areas <= max_area)
        extent_ok = extent <= self.calyx_max_component_extent_fraction * diameter
        candidates = np.flatnonzero((area_ok & extent_ok)[1:]) + 1
        if diagnostics is not None:
            diagnostics.update(green_pixels=int(areas[1:].sum()), green_components=count - 1,
                               area_rejected_components=int(np.count_nonzero(~area_ok[1:])),
                               extent_rejected_components=int(np.count_nonzero((area_ok & ~extent_ok)[1:])),
                               candidate_components=len(candidates))
            details = diagnostics['component_details']
            for label, (x, y, width, height, area) in enumerate(stats[1:].tolist(), 1):
                stage = 'area' if not area_ok[label] else 'extent' if not extent_ok[label] else None
                details.append(dict(label=label, bbox_xywh=[x + origin[0], y + origin[1], width, height],
                                    area_px=area, area_fraction=area / fruit_area,
                                    extent_px=max(width, height), extent_fraction=max(width, height) / diameter,
                                    rejection_stage=stage, selected=False))
        if not len(candidates):
            if diagnostics is not None:
                diagnostics['state'] = 'no_candidate_components'
            return None

        # Zero padding defines the true boundary even if the fruit touches the crop.
        fruit_distance = cv2.distanceTransform(np.pad(mask, 1), cv2.DIST_L2, 3)[1:-1, 1:-1]
        green_distance = cv2.distanceTransform(np.pad(green, 1), cv2.DIST_L2, 3)[1:-1, 1:-1]
        selected = np.zeros(count, dtype=bool)
        for label in candidates:
            x, y, width, height, _ = stats[label]
            box = np.s_[y:y+height, x:x+width]
            component = labels[box] == label
            depth_from_edge = fruit_distance[box][component]
            width_estimate = 2 * float(green_distance[box][component].max())
            minimum_depth, maximum_depth = float(depth_from_edge.min()), float(depth_from_edge.max())
            aspect_ratio = int(extent[label]) / width_estimate
            edge_fraction = np.count_nonzero(depth_from_edge <= self.calyx_edge_contact_distance_px) / len(depth_from_edge)
            starts_near_edge = minimum_depth <= self.calyx_root_edge_distance_px
            extends_inward = maximum_depth >= self.calyx_min_root_depth_fraction * diameter
            slender = aspect_ratio >= self.calyx_min_root_aspect_ratio
            limited_edge_contact = edge_fraction <= self.calyx_max_root_edge_fraction
            width_ok = width_estimate <= self.calyx_max_width_fraction * diameter
            stem_connected = width_ok and stem_nearby is not None and bool(np.any(stem_nearby[box] & component))
            rooted_inward = width_ok and starts_near_edge and extends_inward and slender and limited_edge_contact
            selected[label] = stem_connected or rooted_inward
            if diagnostics is not None:
                stage = 'width' if not width_ok else 'shape' if not selected[label] else None
                if stage is not None:
                    diagnostics[f'{stage}_rejected_components'] += 1
                diagnostics['stem_connected_components'] += int(stem_connected)
                diagnostics['rooted_inward_components'] += int(rooted_inward)
                details[label - 1].update(width_estimate_px=width_estimate, width_fraction=width_estimate / diameter,
                    min_depth_from_edge_px=minimum_depth, max_depth_from_edge_px=maximum_depth,
                    edge_pixel_fraction=edge_fraction, edge_contact_distance_px=self.calyx_edge_contact_distance_px,
                    aspect_ratio=aspect_ratio, stem_connected=stem_connected, rooted_inward=rooted_inward,
                    root_conditions=dict(starts_near_edge=starts_near_edge, extends_inward=extends_inward,
                                         slender_enough=slender, limited_edge_contact=limited_edge_contact),
                    rejection_stage=stage, selected=bool(selected[label]))
        selected_pixels = int(areas[selected].sum())
        if diagnostics is not None:
            diagnostics.update(selected_components=int(np.count_nonzero(selected)), selected_pixels=selected_pixels,
                               state='shape_rejected' if not selected_pixels else
                               'selected_area_over_limit' if selected_pixels > max_area else 'shape_selected')
        if not selected_pixels or selected_pixels > max_area:
            return None
        return selected[labels]

    def estimate(self, hsv, mask, *, stem_nearby=None, calyx_contours=None, calyx_diagnostics=None):
        result = dict(metric='red_fraction_of_valid_mask_pixels', score=None,
                      is_ripe=None, status='UNKNOWN', reason='mask_missing',
                      threshold=self.threshold, uncertainty_margin=self.margin,
                      mask_pixels=0, sample_pixels=0, valid_pixels=0,
                      valid_fraction=None, red_pixels=0,
                      calyx_excluded_pixels=0, score_before_calyx_filter=None)
        if calyx_diagnostics is not None:
            calyx_diagnostics.update(state='not_checked' if self.enabled and self.calyx_enabled else 'disabled',
                                     green_pixels=0, green_components=0, area_rejected_components=0,
                                     extent_rejected_components=0, candidate_components=0,
                                     width_rejected_components=0, shape_rejected_components=0,
                                     stem_connected_components=0, rooted_inward_components=0,
                                     selected_components=0, selected_pixels=0, component_details=[])
        if not self.enabled:
            return dict(result, status='DISABLED', reason='disabled')
        if mask is None:
            return result  # Do not substitute a bbox containing background.
        mask = np.asarray(mask)
        if mask.shape != hsv.shape[:2] or not np.isfinite(mask).all():
            return dict(result, reason='invalid_mask')
        mask = mask.astype(np.uint8)
        mask_pixels = int(np.count_nonzero(mask))
        result['mask_pixels'] = mask_pixels
        if mask_pixels < self.min_mask_pixels:
            return dict(result, reason='mask_too_small')
        x, y, width, height = cv2.boundingRect(mask)
        region = np.s_[y:y+height, x:x+width]
        fruit_mask = mask[region]
        sample = fruit_mask
        if self.kernel is not None:
            sample = cv2.erode(sample, self.kernel, borderType=cv2.BORDER_CONSTANT, borderValue=0)
        sample = sample.astype(bool)
        sample_pixels = int(np.count_nonzero(sample))
        result['sample_pixels'] = sample_pixels
        if sample_pixels < self.min_valid_pixels:
            return dict(result, reason='eroded_mask_too_small')
        roi = hsv[region]
        hue, saturation, value = roi[..., 0], roi[..., 1], roi[..., 2]
        valid = sample & (saturation >= self.min_saturation) & (value >= self.min_value)
        valid_pixels = int(np.count_nonzero(valid))
        valid_fraction = valid_pixels/sample_pixels
        result.update(valid_pixels=valid_pixels, valid_fraction=valid_fraction)
        if valid_pixels < self.min_valid_pixels or valid_fraction < self.min_valid_fraction:
            return dict(result, reason='insufficient_color_pixels')
        red_hue = (hue <= self.hue_low_max) | (hue >= self.hue_high_min)
        red_pixels = int(np.count_nonzero(valid & red_hue))
        score = red_pixels/valid_pixels
        if self.calyx_enabled:
            calyx = self._calyx_mask(roi, fruit_mask, mask_pixels, red_hue,
                                     None if stem_nearby is None else stem_nearby[region],
                                     (x, y), calyx_diagnostics)
            if calyx is not None:
                excluded = valid & calyx
                removed = int(np.count_nonzero(excluded))
                remaining = valid_pixels - removed
                remaining_sample = sample_pixels - removed
                if (removed and remaining >= self.min_valid_pixels and
                        remaining / remaining_sample >= self.min_valid_fraction):
                    result.update(calyx_excluded_pixels=removed, score_before_calyx_filter=score,
                                  sample_pixels=remaining_sample, valid_pixels=remaining,
                                  valid_fraction=remaining / remaining_sample)
                    score = red_pixels / remaining
                    if calyx_diagnostics is not None:
                        calyx_diagnostics.update(state='excluded', excluded_valid_pixels=removed)
                    if calyx_contours is not None:
                        contours, _ = cv2.findContours(excluded.astype(np.uint8), cv2.RETR_EXTERNAL,
                                                       cv2.CHAIN_APPROX_SIMPLE, offset=(x, y))
                        calyx_contours.extend(contours)
                elif calyx_diagnostics is not None:
                    state = 'rejected_insufficient_remaining_pixels' if removed else 'selected_but_no_valid_pixels'
                    calyx_diagnostics.update(state=state, excluded_valid_pixels=removed)
        if score >= self.threshold+self.margin:
            status, is_ripe = 'RIPE', True
        elif score < self.threshold-self.margin:
            status, is_ripe = 'UNRIPE', False
        else:
            status, is_ripe = 'UNCERTAIN', None
        return dict(result, score=score, red_pixels=red_pixels,
                    is_ripe=is_ripe, status=status, reason='ok')
