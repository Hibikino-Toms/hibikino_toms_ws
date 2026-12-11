from pathlib import Path

import cv2
import numpy as np
import yaml

from vision_pkg.modules.realtime_ripeness import RealtimeRipeness, ripeness_config_for
from vision_pkg.vison_sevice_realtime import load_realtime_config


def estimate(hsv, mask, *, enabled=True, stem=None, contours=None):
    settings = {'ripe_threshold': .8, 'mask_erode_px': 2, 'calyx_filter': {'enabled': enabled}}
    return RealtimeRipeness(settings).estimate(hsv, mask, stem_nearby=stem, calyx_contours=contours)


def fruit(radius=26):
    mask = np.zeros((92, 110), dtype=np.uint8)
    cv2.circle(mask, (54, 47), radius, 1, -1)
    hsv = np.full((*mask.shape, 3), (4, 200, 170), dtype=np.uint8)
    return hsv, mask


def test_thin_calyx_at_the_fruit_margin_is_excluded_without_changing_the_mask():
    hsv, mask = fruit()
    hsv[19:44, 43:48] = (55, 200, 170)
    original = mask.copy()
    before = estimate(hsv, mask, enabled=False)
    contours = []
    after = estimate(hsv, mask, contours=contours)

    assert after['calyx_excluded_pixels'] > 0
    assert after['red_pixels'] == before['red_pixels']
    assert after['valid_pixels'] == before['valid_pixels'] - after['calyx_excluded_pixels']
    assert after['score_before_calyx_filter'] == before['score']
    assert after['score'] > before['score']
    assert cv2.boundingRect(contours[0])[0] == 43
    np.testing.assert_array_equal(mask, original)


def test_broad_green_fruit_skin_and_thin_perimeter_are_kept():
    hsv, mask = fruit()
    hsv[47:] = (55, 200, 170)
    perimeter = (mask != 0) & (cv2.erode(mask, np.ones((5, 5), np.uint8)) == 0)
    hsv[perimeter & (np.indices(mask.shape)[0] < 32)] = (55, 200, 170)
    after = estimate(hsv, mask)

    assert after == estimate(hsv, mask, enabled=False)
    assert after['status'] == 'UNRIPE'


def test_peduncle_can_support_a_local_interior_candidate():
    hsv, mask = fruit()
    hsv[32:40, 51:58] = (55, 200, 170)
    stem = np.zeros(mask.shape, dtype=bool)
    stem[32, 53] = True

    assert estimate(hsv, mask)['calyx_excluded_pixels'] == 0
    assert estimate(hsv, mask, stem=stem)['calyx_excluded_pixels'] == 56


def test_small_fruit_keeps_original_estimate_even_with_peduncle_support():
    hsv, mask = fruit(radius=10)
    hsv[39:48, 52:55] = (55, 200, 170)
    stem = np.zeros(mask.shape, dtype=bool)
    stem[40, 53] = True

    assert estimate(hsv, mask, stem=stem) == estimate(hsv, mask, enabled=False)


def test_harvest_and_both_previews_use_the_camera_profile(tmp_path):
    directory = Path(__file__).resolve().parents[1] / 'config'
    unified_path = directory / 'vision_grab_harvest.yaml'
    unified = yaml.safe_load(unified_path.read_text())
    effective_path = tmp_path / 'grab_tracking.yaml'
    effective_path.write_text(yaml.safe_dump(unified['tracking']))

    d405_path, d405, _ = load_realtime_config(directory, '', 'd405')
    d435_path, d435, _ = load_realtime_config(directory, '', 'd435')
    _, effective, _ = load_realtime_config(directory, str(effective_path), 'd405')
    _, explicit, _ = load_realtime_config(directory, str(unified_path), 'd405')
    _, legacy, _ = load_realtime_config(directory, str(d405_path), 'd405')

    assert d405_path.name == 'realtime_detector.yaml'
    assert d435_path == unified_path
    assert d405['ripeness'] == effective['ripeness'] == explicit['ripeness']
    assert ripeness_config_for(d435, 'd435') == ripeness_config_for(effective, 'd435')
    assert RealtimeRipeness(legacy['ripeness']).threshold == .6

    hsv, mask = fruit()
    hsv[34:44, 52:55] = (55, 200, 170)
    tuned = RealtimeRipeness(d405['ripeness'])
    scout = RealtimeRipeness(ripeness_config_for(d435, 'd435'))
    detail = {}
    assert tuned.estimate(hsv, mask, calyx_diagnostics=detail)['calyx_excluded_pixels'] == 30
    assert scout.estimate(hsv, mask)['calyx_excluded_pixels'] == 0
    assert detail['state'] == 'excluded'
    assert detail['component_details'][0]['bbox_xywh'] == [52, 34, 3, 10]


def test_calyx_root_distance_and_edge_contact_width_are_independent():
    hsv, mask = fruit()
    hsv[34:44, 52:55] = (55, 200, 170)
    calyx = dict(enabled=True, root_edge_distance_px=40, edge_contact_distance_px=1.5)
    ripeness = RealtimeRipeness({'calyx_filter': calyx})
    assert ripeness.estimate(hsv, mask)['calyx_excluded_pixels'] == 30

    calyx['edge_contact_distance_px'] = 40
    ripeness = RealtimeRipeness({'calyx_filter': calyx})
    diagnostic = {}
    assert ripeness.estimate(hsv, mask, calyx_diagnostics=diagnostic)['calyx_excluded_pixels'] == 0
    conditions = diagnostic['component_details'][0]['root_conditions']
    assert conditions['starts_near_edge'] and not conditions['limited_edge_contact']
