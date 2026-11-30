#!/usr/bin/env python3
"""Compare independent RGB-D tomato diameter estimators on a D405.

This tool is intentionally standalone. It does not import the workspace's
vision or grasp packages and never sends robot commands.
"""

import argparse
import csv
import json
import math
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
import pyrealsense2 as rs
from scipy.optimize import least_squares
from scipy.spatial import ConvexHull, QhullError
from scipy.spatial.distance import pdist
from ultralytics import YOLO


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--serial", default="", help="D405 serial, empty selects the only D405")
    parser.add_argument("--weights", default="test/yolo26l_tomato_bigsizev2-100.pt")
    parser.add_argument("--out", default="", help="Output directory, defaults to records/d405_diameter_TIMESTAMP")
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--fps", type=int, default=30)
    parser.add_argument("--imgsz", type=int, default=640)
    parser.add_argument("--conf", type=float, default=0.25)
    parser.add_argument("--device", default="0")
    parser.add_argument("--half", action="store_true", help="Use FP16 inference on a CUDA device")
    parser.add_argument("--frames", type=int, default=0, help="Stop after N processed frames, 0 runs until q")
    parser.add_argument("--min-depth", type=float, default=0.08)
    parser.add_argument("--max-depth", type=float, default=1.50)
    return parser.parse_args()


def select_camera(serial):
    context = rs.context()
    devices = [device for device in context.query_devices()
               if device.get_info(rs.camera_info.product_id).lower() == "0b5b"]
    if serial:
        devices = [device for device in devices
                   if device.get_info(rs.camera_info.serial_number) == serial]
    if len(devices) != 1:
        available = [device.get_info(rs.camera_info.serial_number) for device in devices]
        raise RuntimeError(f"Expected one matching D405, found serials={available}")
    return devices[0].get_info(rs.camera_info.serial_number)


def point_cloud(mask, depth_m, intrinsics, minimum_depth, maximum_depth):
    height, width = depth_m.shape
    ys, xs = np.nonzero(mask)
    if len(xs) < 30:
        return np.empty((0, 3), dtype=np.float32), (xs, ys, np.empty(0))

    values = depth_m[ys, xs]
    valid = np.isfinite(values) & (values >= minimum_depth) & (values <= maximum_depth)
    xs, ys, values = xs[valid], ys[valid], values[valid]
    if len(values) < 30:
        return np.empty((0, 3), dtype=np.float32), (xs, ys, values)

    # Remove a disconnected background layer while retaining the visible curved surface.
    near_limit = float(np.percentile(values, 10)) + 0.10
    keep = values <= near_limit
    xs, ys, values = xs[keep], ys[keep], values[keep]
    if len(values) > 1800:
        sample = np.linspace(0, len(values) - 1, 1800, dtype=np.int32)
        xs, ys, values = xs[sample], ys[sample], values[sample]

    x_m = (xs.astype(np.float32) - intrinsics.ppx) * values / intrinsics.fx
    y_m = (ys.astype(np.float32) - intrinsics.ppy) * values / intrinsics.fy
    points = np.column_stack((x_m, y_m, values)).astype(np.float32)
    return points, (xs, ys, values)


def estimate_methods(mask, depth_m, points, intrinsics):
    times_ms = {}
    estimates = {}

    start = time.perf_counter()
    ys, xs = np.nonzero(mask)
    if len(xs) >= 2 and len(points):
        # Use the same foreground-filtered depth set as the 3D estimators.
        z = float(np.median(points[:, 2]))
        width_m = (int(xs.max()) - int(xs.min()) + 1) * z / intrinsics.fx
        height_m = (int(ys.max()) - int(ys.min()) + 1) * z / intrinsics.fy
        estimates["bbox_depth_mm"] = 1000.0 * max(width_m, height_m)
    else:
        estimates["bbox_depth_mm"] = math.nan
    times_ms["bbox_depth"] = (time.perf_counter() - start) * 1000.0

    start = time.perf_counter()
    if len(points) >= 10:
        centered = points - np.mean(points, axis=0)
        _, _, axes = np.linalg.svd(centered, full_matrices=False)
        projections = centered @ axes.T
        estimates["pca_major_mm"] = 1000.0 * float(np.max(np.ptp(projections, axis=0)))
    else:
        estimates["pca_major_mm"] = math.nan
    times_ms["pca_major"] = (time.perf_counter() - start) * 1000.0

    start = time.perf_counter()
    if len(points) >= 10:
        try:
            hull_points = points[ConvexHull(points).vertices]
        except QhullError:
            hull_points = points
        estimates["max_pair_mm"] = 1000.0 * float(np.max(pdist(hull_points)))
    else:
        estimates["max_pair_mm"] = math.nan
    times_ms["max_pair"] = (time.perf_counter() - start) * 1000.0

    start = time.perf_counter()
    if len(points) >= 30:
        fit_points = points[::max(1, len(points) // 500)]
        initial_center = np.median(fit_points, axis=0)
        initial_radius = float(np.clip(np.median(np.linalg.norm(fit_points - initial_center, axis=1)), .01, .10))
        fit = least_squares(
            lambda parameters: np.linalg.norm(fit_points - parameters[:3], axis=1) - parameters[3],
            np.r_[initial_center, initial_radius],
            bounds=(np.r_[initial_center - .08, .01], np.r_[initial_center + .08, .10]),
            loss="soft_l1", f_scale=.003, max_nfev=80,
        )
        estimates["sphere_diameter_mm"] = 2000.0 * float(fit.x[3])
        estimates["sphere_residual_mm"] = 1000.0 * float(np.median(np.abs(fit.fun)))
    else:
        estimates["sphere_diameter_mm"] = math.nan
        estimates["sphere_residual_mm"] = math.nan
    times_ms["sphere_fit"] = (time.perf_counter() - start) * 1000.0
    return estimates, times_ms


def main():
    args = parse_args()
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    output = Path(args.out) if args.out else Path("records") / f"d405_diameter_{stamp}"
    output.mkdir(parents=True, exist_ok=True)
    serial = select_camera(args.serial)
    weights = Path(args.weights).expanduser().resolve()
    if not weights.is_file():
        raise FileNotFoundError(weights)

    model = YOLO(str(weights))
    pipeline = rs.pipeline()
    config = rs.config()
    config.enable_device(serial)
    config.enable_stream(rs.stream.color, args.width, args.height, rs.format.bgr8, args.fps)
    config.enable_stream(rs.stream.depth, args.width, args.height, rs.format.z16, args.fps)
    profile = pipeline.start(config)
    align = rs.align(rs.stream.color)
    depth_scale = profile.get_device().first_depth_sensor().get_depth_scale()
    intrinsics = profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
    window = "D405 diameter methods (q=quit, 1-6=fruit)"
    csv_path = output / "measurements.csv"
    print(f"D405 serial={serial} {args.width}x{args.height}@{args.fps}fps")
    print(f"weights={weights} device={args.device} half={args.half}")
    print(f"output={output.resolve()}")
    print("Select a fruit with keys 1-6. Estimates use the same instance mask and aligned depth.")

    rows = []
    frame_number = 0
    selected_index = 0
    try:
        while args.frames == 0 or frame_number < args.frames:
            frames = pipeline.wait_for_frames(timeout_ms=5000)
            aligned = align.process(frames)
            color_frame, depth_frame = aligned.get_color_frame(), aligned.get_depth_frame()
            if not color_frame or not depth_frame:
                continue
            image = np.asanyarray(color_frame.get_data()).copy()
            depth_m = np.asanyarray(depth_frame.get_data()).astype(np.float32) * depth_scale

            infer_start = time.perf_counter()
            result = model.predict(image, imgsz=args.imgsz, conf=args.conf, device=args.device,
                                   half=args.half, verbose=False)[0]
            inference_ms = (time.perf_counter() - infer_start) * 1000.0
            detections = []
            if result.masks is not None and result.boxes is not None:
                masks = result.masks.data.cpu().numpy()
                for index, raw_mask in enumerate(masks):
                    if int(result.boxes.cls[index].item()) != next(
                            (key for key, name in model.names.items() if name.casefold() == "tomato"), -1):
                        continue
                    mask = cv2.resize(raw_mask, (args.width, args.height), interpolation=cv2.INTER_NEAREST) > .5
                    points, _ = point_cloud(mask, depth_m, intrinsics, args.min_depth, args.max_depth)
                    estimates, timings = estimate_methods(mask, depth_m, points, intrinsics)
                    detections.append((mask, estimates, timings, float(result.boxes.conf[index].item()), len(points)))

            if detections:
                selected_index = min(selected_index, len(detections)-1)
            view = image.copy()
            for index, (mask, estimates, timings, confidence, count) in enumerate(detections):
                color = (0, 255, 255) if index == selected_index else (60, 180, 60)
                overlay = view.copy()
                overlay[mask] = color
                view = cv2.addWeighted(view, .72, overlay, .28, 0)
                ys, xs = np.nonzero(mask)
                if len(xs):
                    x, y = int(xs.min()), max(18, int(ys.min()) - 5)
                    label = (f"{index+1} max={estimates['max_pair_mm']:.1f} "
                             f"pca={estimates['pca_major_mm']:.1f} "
                             f"sph={estimates['sphere_diameter_mm']:.1f}mm")
                    cv2.putText(view, label, (x, y), cv2.FONT_HERSHEY_SIMPLEX, .43, color, 1, cv2.LINE_AA)
                row = dict(frame=frame_number, detection=index, confidence=confidence,
                           selected=(index == selected_index), point_count=count,
                           inference_ms=inference_ms, **estimates,
                           **{f"{key}_ms": value for key, value in timings.items()})
                rows.append(row)
                if index == selected_index:
                    cv2.putText(view, f"bbox={estimates['bbox_depth_mm']:.1f}mm sphere_res={estimates['sphere_residual_mm']:.1f}mm",
                                (8, args.height-28), cv2.FONT_HERSHEY_SIMPLEX, .55, (255,255,255), 2, cv2.LINE_AA)
            cv2.putText(view, f"infer {inference_ms:.1f} ms | detections {len(detections)} | frame {frame_number}",
                        (8, 22), cv2.FONT_HERSHEY_SIMPLEX, .55, (255,255,255), 2, cv2.LINE_AA)
            cv2.imshow(window, view)
            key = cv2.waitKey(1) & 0xFF
            if key == ord("q") or key == 27:
                break
            if ord("1") <= key <= ord("6"):
                selected_index = key - ord("1")
            if frame_number % 30 == 0:
                cv2.imwrite(str(output / f"frame_{frame_number:06d}.jpg"), view)
            frame_number += 1
    finally:
        pipeline.stop()
        cv2.destroyAllWindows()

    if rows:
        with csv_path.open("w", newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
        numeric = ["bbox_depth_mm", "pca_major_mm", "max_pair_mm", "sphere_diameter_mm",
                   "bbox_depth_ms", "pca_major_ms", "max_pair_ms", "sphere_fit_ms", "inference_ms"]
        def summarize(items):
            result = {}
            for name in numeric:
                values = np.asarray([row[name] for row in items], dtype=np.float64)
                values = values[np.isfinite(values)]
                result[name] = {
                    "count": int(len(values)),
                    "median": float(np.median(values)) if len(values) else math.nan,
                    "p05": float(np.percentile(values, 5)) if len(values) else math.nan,
                    "p95": float(np.percentile(values, 95)) if len(values) else math.nan,
                    "mean": float(np.mean(values)) if len(values) else math.nan,
                    "std": float(np.std(values)) if len(values) else math.nan,
                }
            return result
        summary = {
            "all_detections_pooled": summarize(rows),
            "selected_detection_per_frame": summarize([row for row in rows if row["selected"]]),
        }
        (output / "summary.json").write_text(json.dumps({"serial": serial, "frames": frame_number,
            "rows": len(rows), "weights": str(weights), "methods": summary}, indent=2), encoding="utf-8")
    print(f"Saved measurements to {csv_path.resolve()}")
    print("Diameter is visible-surface estimate. Compare against caliper measurements for accuracy.")


if __name__ == "__main__":
    main()
