"""Observed branch support and a rounded fruit body, shared by both tracers."""
import cv2
import numpy as np


def fruit_body(mask, cfg):
    """Remove thin stem/sepal appendages; this is a body estimate, not a calyx."""
    mask = mask.astype(np.uint8)
    if not cfg.get('fruit_body_enabled', False):
        return mask.astype(bool)
    radius = float(cv2.distanceTransform(mask, cv2.DIST_L2, 5).max())
    opening = max(1, int(round(radius * cfg.get('fruit_body_opening_ratio', .22))))
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2*opening+1,)*2)
    body = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    count, labels, stats, _ = cv2.connectedComponentsWithStats(body)
    if count <= 1:
        return np.zeros_like(mask, bool)
    return labels == 1+int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))


def branch_support(frame, selected, cfg):
    p = cfg['perception']
    raw = frame.detections[selected['index']]['mask'].astype(bool)
    body = fruit_body(raw, p)
    other = np.zeros_like(body)
    main = np.zeros_like(body)
    ped = np.zeros_like(body)
    for i, d in enumerate(frame.detections):
        if d.get('mask') is None:
            continue
        name = d['class_name'].lower()
        if name == 'tomato' and i != selected['index']:
            other |= fruit_body(d['mask'], p)
        elif name == 'main-stem':
            main |= d['mask'].astype(bool)
        elif name == 'peduncle':
            ped |= d['mask'].astype(bool)
    hsv = cv2.cvtColor(frame.rgb, cv2.COLOR_BGR2HSV)
    color = cv2.inRange(hsv, np.array(p['hsv_lower']), np.array(p['hsv_upper'])).astype(bool)
    roi = cv2.dilate(raw.astype(np.uint8), np.ones((2*p['roi_margin_px']+1,)*2, np.uint8)).astype(bool)
    valid = np.isfinite(frame.depth) & (frame.depth > .03) & (frame.depth < 1.)
    depth_mask = valid.copy()
    diagnostic = dict(body_pixels=int(body.sum()), raw_fruit_pixels=int(raw.sum()),
                      color_pixels=int(np.count_nonzero(color & roi)), depth_interval_m=None)
    if p.get('branch_depth_gate_enabled', False):
        inner = cv2.erode(body.astype(np.uint8), np.ones((3,3),np.uint8)).astype(bool)
        z = frame.depth[inner & valid]
        if len(z) < 25:
            depth_mask[:] = False
            diagnostic['reason'] = 'fruit_body_depth_missing'
        else:
            # Robust body interval. No depth is filled or replaced by a fruit
            # depth: pixels outside this interval are missing branch support.
            qlo, qhi = np.quantile(z, [.1,.9])
            pad = p.get('branch_depth_margin_m', .035)
            lo, hi = max(.03, qlo-pad), min(1., qhi+pad)
            depth_mask &= (frame.depth >= lo) & (frame.depth <= hi)
            diagnostic['depth_interval_m'] = [float(lo),float(hi)]
    forbidden = cv2.dilate((other | main).astype(np.uint8),np.ones((5,5),np.uint8)).astype(bool)
    support = color & roi & ~forbidden & depth_mask
    band = cv2.dilate(body.astype(np.uint8), np.ones((2*p['root_band_px']+1,)*2,np.uint8)).astype(bool)
    inner = cv2.erode(body.astype(np.uint8),np.ones((3,3),np.uint8)).astype(bool)
    diagnostic.update(supported_pixels=int(support.sum()),
        background_or_invalid_pixels_removed=int(np.count_nonzero(color & roi & ~forbidden & ~depth_mask)),
        attachment_kind='rounded_body_contact_hypothesis' if p.get('fruit_body_enabled') else 'raw_mask_contact_hypothesis')
    return dict(body=body, other=other, main=main, ped=ped, color=color,
                support=support, contact_band=band & ~inner, depth_mask=depth_mask,
                diagnostic=diagnostic)
