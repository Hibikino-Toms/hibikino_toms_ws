#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
robot_recorder.py
=================
机器人相机录像工具（用于采集数据集）

- 实时全屏显示相机画面（640x640 自动等比放大到全屏，不变形）
- 可选接入 YOLO 模型，实时显示识别结果，确认当前拍摄能否被识别
- 每段录像同时保存两份视频（帧数、时长一致，可逐帧对照）：
    robot_时间.mp4         相机原始画面（做数据集用，不含任何框和文字）
    robot_时间_yolo.mp4    YOLO 识别结果画面（--annot-video screen 时与屏幕显示完全一样）
  另外默认还保存逐帧 JPG：robot_时间_frames/
- 录像在独立线程写盘，即使 YOLO 推理慢也不会丢帧
- 支持手动曝光 / 增益（过亮过暗时用）

示例
----
# USB 相机 0，640x640，带 YOLO
python3 robot_recorder.py --source 0 --model best.pt

# 只录像，不跑 YOLO，启动就开始录
python3 robot_recorder.py --source 0 --record-on-start

# RealSense（注意：RealSense 彩色流不支持 640x640，可用 --square 中心裁剪成正方形）
python3 robot_recorder.py --source realsense --width 640 --height 480 --square --model best.pt

# 过亮/过暗：手动曝光 + 增益（启动时会打印可用范围）
python3 robot_recorder.py --source 0 --exposure 100 --gain 20

按键
----
[空格]/[v]  开始 / 停止录像（每次生成一个新文件）
[c]         保存当前原始画面为图片（单张截图）
[y]         YOLO 识别 开 / 关
[f]         全屏 / 窗口 切换
[ / ]       曝光 减 / 增（自动切为手动曝光）
- / =       增益 减 / 增
[e]         自动曝光 开 / 关
[q]/[ESC]   退出（正在录的视频会正常保存）
"""

import argparse
import os
import queue
import shutil
import subprocess
import threading
import time
from datetime import datetime

import cv2
import numpy as np


# ============================================================
# 相机
# ============================================================
class Camera:
    """后台线程持续取帧；录像时每一帧都送去写盘，显示/YOLO 只取最新一帧"""

    def __init__(self, args):
        self.args = args
        self.frame = None
        self.frame_id = -1
        self.cam_fps = 0.0
        self.stopped = False
        self.cond = threading.Condition()
        self.recorder = None          # 由主线程设置，非 None 时每帧都写入
        self.rs_pipe = self.cap = self.rs_sensor = None
        self.actual_exposure = None
        self._manual = args.exposure is not None
        self._open()
        self.th = threading.Thread(target=self._loop, daemon=True)
        self.th.start()

    # ---------- 打开 ----------
    def _open(self):
        a = self.args
        if a.source.lower() == "realsense":
            import pyrealsense2 as rs
            self.rs = rs
            self.rs_pipe = rs.pipeline()
            cfg = rs.config()
            if a.serial:
                cfg.enable_device(a.serial)
            cfg.enable_stream(rs.stream.color, a.width, a.height, rs.format.bgr8, a.fps)
            profile = self.rs_pipe.start(cfg)
            print(f"[Camera] RealSense {a.serial or '(默认)'} {a.width}x{a.height}@{a.fps}")
            self._setup_rs(profile)
        else:
            src = a.source
            if "!" in src:
                self.cap = cv2.VideoCapture(src, cv2.CAP_GSTREAMER)
            else:
                dev = int(src) if src.isdigit() else src
                self.cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
                self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*a.cam_fourcc))
                self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, a.width)
                self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, a.height)
                self.cap.set(cv2.CAP_PROP_FPS, a.fps)
                self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            if not self.cap.isOpened():
                raise RuntimeError(f"无法打开相机: {src}")
            w = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))
            h = int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
            print(f"[Camera] {src} 实际分辨率 {w}x{h} @ {self.cap.get(cv2.CAP_PROP_FPS):.0f}fps")
            if (w, h) != (a.width, a.height):
                print(f"[Camera] ⚠ 相机没有按要求输出 {a.width}x{a.height}。"
                      f"可用 `v4l2-ctl -d /dev/video{src if src.isdigit() else ''} --list-formats-ext` 查看支持的分辨率")
            self._setup_v4l2()

    # ---------- 曝光：RealSense ----------
    def _rs_set(self, opt, val):
        s = self.rs_sensor
        if s is None or not s.supports(opt):
            return None
        r = s.get_option_range(opt)
        val = float(np.clip(val, r.min, r.max))
        if r.step > 0:
            val = r.min + round((val - r.min) / r.step) * r.step
        try:
            s.set_option(opt, val)
            return val
        except Exception as e:
            print(f"[Exposure] 设置失败: {e}")
            return None

    def _rs_get(self, opt):
        s = self.rs_sensor
        try:
            return s.get_option(opt) if s is not None and s.supports(opt) else None
        except Exception:
            return None

    def _setup_rs(self, profile):
        rs, a = self.rs, self.args
        dev = profile.get_device()
        for getter in (dev.first_color_sensor, dev.first_depth_sensor):
            try:
                self.rs_sensor = getter()
                break
            except Exception:
                continue
        if self.rs_sensor is None:
            return
        for opt, name in [(rs.option.exposure, "exposure"), (rs.option.gain, "gain")]:
            if self.rs_sensor.supports(opt):
                r = self.rs_sensor.get_option_range(opt)
                print(f"[Exposure] {name} 范围 {r.min:.0f}~{r.max:.0f} (默认 {r.default:.0f})")
        self._rs_set(rs.option.auto_exposure_priority, 0)  # 固定帧率
        if a.exposure is not None:
            self._rs_set(rs.option.enable_auto_exposure, 0)
            print(f"[Exposure] 手动曝光 {self._rs_set(rs.option.exposure, a.exposure)}")
        else:
            self._rs_set(rs.option.enable_auto_exposure, 1)
        if a.gain is not None:
            print(f"[Exposure] gain {self._rs_set(rs.option.gain, a.gain)}")

    # ---------- 曝光：USB / V4L2 ----------
    def _v4l2_auto(self, on):
        # V4L2 后端：3=自动, 1=手动（旧版 OpenCV 用 0.75 / 0.25）
        v = (3, 0.75) if on else (1, 0.25)
        if not self.cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, v[0]):
            self.cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, v[1])

    def _setup_v4l2(self):
        a = self.args
        if a.exposure is not None:
            self._v4l2_auto(False)
            self.cap.set(cv2.CAP_PROP_EXPOSURE, a.exposure)
            print(f"[Exposure] 手动曝光 {self.cap.get(cv2.CAP_PROP_EXPOSURE)}")
        if a.gain is not None:
            self.cap.set(cv2.CAP_PROP_GAIN, a.gain)

    # ---------- 运行中调节 ----------
    def adjust_exposure(self, factor):
        if self.rs_pipe is not None:
            rs = self.rs
            cur = self.actual_exposure if not self._manual and self.actual_exposure else self._rs_get(rs.option.exposure)
            if cur is None:
                return
            self._rs_set(rs.option.enable_auto_exposure, 0)
            v = self._rs_set(rs.option.exposure, max(1.0, cur * factor))
        else:
            if not self._manual:
                self._v4l2_auto(False)
            self.cap.set(cv2.CAP_PROP_EXPOSURE, max(1.0, self.cap.get(cv2.CAP_PROP_EXPOSURE) * factor))
            v = self.cap.get(cv2.CAP_PROP_EXPOSURE)
        self._manual = True
        print(f"[Exposure] 手动 exposure={v}")

    def adjust_gain(self, delta):
        if self.rs_pipe is not None:
            cur = self._rs_get(self.rs.option.gain)
            if cur is not None:
                print(f"[Exposure] gain={self._rs_set(self.rs.option.gain, cur + delta)}")
        else:
            self.cap.set(cv2.CAP_PROP_GAIN, self.cap.get(cv2.CAP_PROP_GAIN) + delta)
            print(f"[Exposure] gain={self.cap.get(cv2.CAP_PROP_GAIN)}")

    def toggle_auto(self):
        self._manual = not self._manual
        if self.rs_pipe is not None:
            if self._manual and self.actual_exposure:  # 沿用当前自动曝光值，画面不突变
                self._rs_set(self.rs.option.enable_auto_exposure, 0)
                self._rs_set(self.rs.option.exposure, self.actual_exposure)
            else:
                self._rs_set(self.rs.option.enable_auto_exposure, 0 if self._manual else 1)
        else:
            self._v4l2_auto(not self._manual)
        print(f"[Exposure] 自动曝光 {'OFF' if self._manual else 'ON'}")

    def exposure_text(self):
        if self.rs_pipe is not None:
            exp = self.actual_exposure or self._rs_get(self.rs.option.exposure)
            gain = self._rs_get(self.rs.option.gain)
        else:
            exp, gain = self.cap.get(cv2.CAP_PROP_EXPOSURE), self.cap.get(cv2.CAP_PROP_GAIN)
        f = lambda v: "--" if v is None else f"{v:.0f}"
        return f"Exp {'MANUAL' if self._manual else 'AUTO'} {f(exp)}  Gain {f(gain)}"

    # ---------- 取帧 ----------
    def _grab(self):
        if self.rs_pipe is not None:
            frames = self.rs_pipe.wait_for_frames(5000)
            c = frames.get_color_frame()
            if not c:
                return None
            try:
                md = self.rs.frame_metadata_value.actual_exposure
                if c.supports_frame_metadata(md):
                    self.actual_exposure = float(c.get_frame_metadata(md))
            except Exception:
                pass
            return np.asanyarray(c.get_data()).copy()
        ok, img = self.cap.read()
        return img if ok else None

    def _square(self, img):
        """中心裁剪成正方形（相机不支持 640x640 时用）"""
        h, w = img.shape[:2]
        s = min(h, w)
        y0, x0 = (h - s) // 2, (w - s) // 2
        return np.ascontiguousarray(img[y0:y0 + s, x0:x0 + s])

    def _loop(self):
        cnt, t0 = 0, time.time()
        while not self.stopped:
            try:
                img = self._grab()
            except Exception as e:
                print(f"[Camera] 取帧失败: {e}")
                time.sleep(0.1)
                continue
            if img is None:
                time.sleep(0.005)
                continue
            if self.args.square:
                img = self._square(img)
            rec = self.recorder
            if rec is not None:
                rec.push(img)       # 原始画面，每一帧都录
            with self.cond:
                self.frame = img
                self.frame_id += 1
                self.cond.notify_all()
            cnt += 1
            if time.time() - t0 >= 1.0:
                self.cam_fps = cnt / (time.time() - t0)
                cnt, t0 = 0, time.time()

    def read(self, last_id, timeout=1.0):
        with self.cond:
            self.cond.wait_for(lambda: self.frame_id != last_id or self.stopped, timeout)
            return self.frame_id, self.frame

    def release(self):
        self.stopped = True
        self.th.join(timeout=2)
        if self.rs_pipe is not None:
            try:
                self.rs_pipe.stop()
            except Exception:
                pass
        if self.cap is not None:
            self.cap.release()


# ============================================================
# 录像（独立线程写盘）
#   每段录像会同时保存（可用 --save 选择）:
#     1) 视频：优先用 ffmpeg 命令行写 H.264 .mp4（Windows/VLC/Jetson 都能播，
#        而且用了分片 mp4，就算程序崩溃/断电，已经录下的部分也能播放）
#        没有 ffmpeg 时退回 OpenCV 内置 MJPG/.avi
#     2) 逐帧 JPG：每一帧单独一张图片，绝对不会"整个文件坏掉"，可直接当数据集用
# ============================================================
def _ffmpeg_encoder():
    """返回可用的 ffmpeg 编码参数，没有 ffmpeg 返回 None"""
    if not shutil.which("ffmpeg"):
        return None
    try:
        enc = subprocess.run(["ffmpeg", "-hide_banner", "-encoders"],
                             capture_output=True, text=True, timeout=5).stdout
    except Exception:
        return None
    if " libx264 " in enc:
        return ["-c:v", "libx264", "-preset", "ultrafast", "-crf", "18", "-g", "30", "-pix_fmt", "yuv420p"]
    if " mpeg4 " in enc:
        return ["-c:v", "mpeg4", "-q:v", "2", "-g", "30", "-pix_fmt", "yuv420p"]
    return None


class Recorder:
    def __init__(self, base, fps, size, video=True, frames=False, jpg_quality=95, tag="原始"):
        self.size = size
        self.video_path = None
        self.frames_dir = None
        self.backend = None
        self.proc = self.writer = None
        self.frames = 0
        self.dropped = 0
        self.errors = []
        self.jpg_quality = jpg_quality
        self.tag = tag

        if video:
            enc = _ffmpeg_encoder()
            if enc is not None:
                self.video_path = base + ".mp4"
                cmd = ["ffmpeg", "-y", "-hide_banner", "-loglevel", "error",
                       "-f", "rawvideo", "-pix_fmt", "bgr24", "-s", f"{size[0]}x{size[1]}",
                       "-r", f"{fps:.3f}", "-i", "-", *enc,
                       "-movflags", "+frag_keyframe+empty_moov+default_base_moof", "-flush_packets", "1",
                       self.video_path]
                self.proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stderr=subprocess.PIPE)
                self.backend = "ffmpeg " + enc[1]
            else:
                self.video_path = base + ".avi"
                self.writer = cv2.VideoWriter(self.video_path, cv2.CAP_OPENCV_MJPEG,
                                              cv2.VideoWriter_fourcc(*"MJPG"), fps, size)
                if not self.writer.isOpened():
                    raise RuntimeError("OpenCV MJPG 写入器打不开")
                self.backend = "OpenCV MJPG (没找到 ffmpeg，建议 sudo apt install ffmpeg)"
            print(f"[Rec] {tag}视频: {self.video_path}  ({self.backend})")
        if frames:
            self.frames_dir = base + "_frames"
            os.makedirs(self.frames_dir, exist_ok=True)
            print(f"[Rec] 逐帧图片: {self.frames_dir}/")

        self.q = queue.Queue(maxsize=300)
        self.t_start = time.time()
        self._stop = False
        self.th = threading.Thread(target=self._loop, daemon=True)
        self.th.start()

    def push(self, img):
        try:
            self.q.put_nowait(img)
        except queue.Full:   # 写盘跟不上才会发生
            self.dropped += 1

    def _loop(self):
        while not (self._stop and self.q.empty()):
            try:
                img = self.q.get(timeout=0.1)
            except queue.Empty:
                continue
            if (img.shape[1], img.shape[0]) != self.size:
                img = cv2.resize(img, self.size)
            try:
                if self.proc is not None:
                    self.proc.stdin.write(np.ascontiguousarray(img).tobytes())
                elif self.writer is not None:
                    self.writer.write(img)
                if self.frames_dir:
                    cv2.imwrite(os.path.join(self.frames_dir, f"{self.frames:06d}.jpg"), img,
                                [cv2.IMWRITE_JPEG_QUALITY, self.jpg_quality])
                self.frames += 1
            except Exception as e:
                if len(self.errors) < 3:
                    self.errors.append(str(e))
                    print(f"[Rec] 写入出错: {e}")

    @property
    def elapsed(self):
        return time.time() - self.t_start

    def close(self):
        self._stop = True
        self.th.join()
        if self.proc is not None:
            try:
                self.proc.stdin.close()
                _, err = self.proc.communicate(timeout=30)
                if self.proc.returncode != 0:
                    print(f"[Rec] ffmpeg 出错: {err.decode(errors='ignore')[-500:]}")
            except Exception as e:
                print(f"[Rec] ffmpeg 结束异常: {e}")
        if self.writer is not None:
            self.writer.release()
        print(f"[Rec] {self.tag}: {self.frames} 帧, {self.elapsed:.1f}s"
              + (f", 丢弃 {self.dropped} 帧" if self.dropped else ""))
        if self.video_path:
            size_mb = os.path.getsize(self.video_path) / 1048576 if os.path.exists(self.video_path) else 0
            cap = cv2.VideoCapture(self.video_path)
            ok, _ = cap.read()
            cap.release()
            print(f"[Rec] 视频 {self.video_path}  {size_mb:.1f} MB  "
                  + ("✓ 校验通过" if ok else "⚠ OpenCV 读不出来（用 VLC 再试；或用逐帧图片）"))
        if self.frames_dir:
            print(f"[Rec] 图片 {self.frames_dir}/  {self.frames} 张")


def start_recording(cam, frame, args, screen_size=None, annotate=True):
    """返回 (原始录像, 识别结果录像)。识别结果录像可能为 None"""
    os.makedirs(args.out, exist_ok=True)
    base = os.path.join(args.out, f"{args.prefix}_{datetime.now():%Y%m%d_%H%M%S}")
    fps = cam.cam_fps if cam.cam_fps > 1 else args.fps   # 用实测帧率，回放速度才对
    size = (frame.shape[1], frame.shape[0])
    raw = Recorder(base, fps, size,
                   video=args.save in ("video", "both"), frames=args.save in ("frames", "both"),
                   jpg_quality=args.jpg_quality, tag="原始")
    annot = None
    if annotate and args.annot_video != "off":
        asize = screen_size if args.annot_video == "screen" else size
        # 识别视频和原始视频同帧率、同帧数，可以逐帧对照
        annot = Recorder(base + "_yolo", fps, asize, video=True, frames=False, tag="识别结果")
    print(f"[Rec] ● 开始录像  {size[0]}x{size[1]} @ {fps:.1f}fps")
    return raw, annot


def overlay_info(img, n_det, infer_ms, yolo_on):
    """识别结果视频上的小字：时间 / 检测数 / 推理耗时"""
    txt = datetime.now().strftime("%H:%M:%S.%f")[:-3]
    txt += f"  det {n_det}  {infer_ms:.0f}ms" if yolo_on else "  YOLO OFF"
    sc = max(0.45, img.shape[1] / 1280)
    cv2.putText(img, txt, (8, img.shape[0] - 10), cv2.FONT_HERSHEY_SIMPLEX, sc, (0, 0, 0), 4, cv2.LINE_AA)
    cv2.putText(img, txt, (8, img.shape[0] - 10), cv2.FONT_HERSHEY_SIMPLEX, sc,
                (0, 255, 0) if (yolo_on and n_det) else (255, 255, 255), 1, cv2.LINE_AA)
    return img


# ============================================================
# YOLO
# ============================================================
class Detector:
    def __init__(self, args):
        from ultralytics import YOLO
        self.model = YOLO(args.model, task=args.task) if args.task else YOLO(args.model)
        self.kw = dict(conf=args.conf, iou=args.iou, imgsz=args.imgsz, verbose=False, half=args.half)
        if args.device:
            self.kw["device"] = args.device
        print(f"[YOLO] 加载 {args.model}")

    def __call__(self, frame):
        t0 = time.perf_counter()
        r = self.model.predict(frame, **self.kw)[0]
        ms = (time.perf_counter() - t0) * 1000
        n = len(r.boxes) if r.boxes is not None else 0
        return r.plot(), n, ms    # plot() 返回新图，不会改动原始帧


# ============================================================
# 显示
# ============================================================
def screen_size():
    """取屏幕分辨率（xrandr），取不到就用 1920x1080"""
    try:
        out = subprocess.run(["xrandr", "--current"], capture_output=True, text=True, timeout=2).stdout
        for line in out.splitlines():
            if "*" in line:
                w, h = line.split()[0].split("x")
                return int(w), int(h)
    except Exception:
        pass
    return 1920, 1080


def fit_to_screen(img, sw, sh):
    """等比放大到屏幕大小，多余部分补黑边（画面不变形）"""
    h, w = img.shape[:2]
    s = min(sw / w, sh / h)
    nw, nh = int(w * s), int(h * s)
    resized = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_LINEAR)
    canvas = np.zeros((sh, sw, 3), np.uint8)
    x0, y0 = (sw - nw) // 2, (sh - nh) // 2
    canvas[y0:y0 + nh, x0:x0 + nw] = resized
    return canvas, x0, y0


def draw_text(img, txt, org, color, scale, thick=2):
    cv2.putText(img, txt, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), thick + 3, cv2.LINE_AA)
    cv2.putText(img, txt, org, cv2.FONT_HERSHEY_SIMPLEX, scale, color, thick, cv2.LINE_AA)


def draw_hud(canvas, x0, info):
    h = canvas.shape[0]
    sc = max(0.6, h / 1080 * 0.9)
    lh = int(36 * sc)
    x = 15  # 黑边区域写字，不挡画面；若无黑边就叠在画面上
    y = lh
    for txt, color in info["lines"]:
        draw_text(canvas, txt, (x, y), color, sc)
        y += lh
    # ---- 录像状态：画面正上方的大横幅 + 录像时整个屏幕红框 ----
    W = canvas.shape[1]
    r = info["rec"]
    if r is not None:
        t = max(8, int(14 * sc))
        cv2.rectangle(canvas, (0, 0), (W - 1, h - 1), (0, 0, 255), t)   # 红色边框
        m, s = divmod(int(r.elapsed), 60)
        txt = f"REC  {m:02d}:{s:02d}   {r.frames} frames"
        bg, fg = (0, 0, 200), (255, 255, 255)
        dot = int(time.time() * 2) % 2 == 0   # 闪烁的圆点
    else:
        txt = "STANDBY  -  press SPACE to record"
        bg, fg = (60, 60, 60), (200, 200, 200)
        dot = False
    bs = sc * 1.3
    (tw, th_), _ = cv2.getTextSize(txt, cv2.FONT_HERSHEY_SIMPLEX, bs, 3)
    pad = int(14 * sc)
    dot_w = int(40 * sc)
    bx0 = (W - tw - dot_w) // 2 - pad
    by0 = int(20 * sc)
    bx1, by1 = bx0 + tw + dot_w + 2 * pad, by0 + th_ + 2 * pad
    cv2.rectangle(canvas, (bx0, by0), (bx1, by1), bg, -1)
    if dot:
        cv2.circle(canvas, (bx0 + pad + dot_w // 3, (by0 + by1) // 2), int(12 * sc), (255, 255, 255), -1)
    cv2.putText(canvas, txt, (bx0 + pad + dot_w, by1 - pad), cv2.FONT_HERSHEY_SIMPLEX, bs, fg, 3, cv2.LINE_AA)
    draw_text(canvas, "[SPACE] rec  [c] snap  [y] yolo  [f] full  [ ] exp  -/= gain  [e] AE  [q] quit",
              (x, h - 15), (200, 200, 200), sc * 0.7, 1)


# ============================================================
# 主程序
# ============================================================
def parse_args():
    p = argparse.ArgumentParser(description="机器人相机录像 + YOLO 实时检测",
                                formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    p.add_argument("--source", default="0", help="相机编号(0) / /dev/videoX / realsense / GStreamer 管线")
    p.add_argument("--serial", default=None, help="RealSense 序列号")
    p.add_argument("--width", type=int, default=640)
    p.add_argument("--height", type=int, default=640)
    p.add_argument("--fps", type=int, default=30)
    p.add_argument("--cam-fourcc", default="MJPG", help="USB 相机输出格式 MJPG / YUYV")
    p.add_argument("--square", action="store_true", help="中心裁剪成正方形 (相机不支持 640x640 时)")
    # 曝光
    p.add_argument("--exposure", type=float, default=None, help="手动曝光值（指定后关闭自动曝光）")
    p.add_argument("--gain", type=float, default=None, help="增益")
    # 录像
    p.add_argument("--out", default="recordings", help="视频保存目录")
    p.add_argument("--prefix", default="robot", help="文件名前缀")
    p.add_argument("--save", choices=["both", "video", "frames"], default="both",
                   help="both: 视频+逐帧JPG / video: 只存视频 / frames: 只存逐帧JPG")
    p.add_argument("--jpg-quality", type=int, default=95, help="逐帧 JPG 质量")
    p.add_argument("--annot-video", choices=["frame", "screen", "off"], default="frame",
                   help="识别结果视频: frame=相机原尺寸画面+YOLO框 / screen=和屏幕显示完全一样(含状态文字,文件大) / off=不存")
    p.add_argument("--record-on-start", action="store_true", help="启动后立即开始录像")
    # YOLO
    p.add_argument("--model", default=None, help="YOLO 权重 (.pt / .engine)，不指定则只录像")
    p.add_argument("--no-yolo-on-start", action="store_true", help="启动时 YOLO 先关闭（按 y 打开）")
    p.add_argument("--conf", type=float, default=0.25)
    p.add_argument("--iou", type=float, default=0.45)
    p.add_argument("--imgsz", type=int, default=640)
    p.add_argument("--task", default=None, help="TensorRT 引擎需要时指定 detect / segment")
    p.add_argument("--device", default=None)
    p.add_argument("--half", action=argparse.BooleanOptionalAction, default=True)
    # 显示
    p.add_argument("--windowed", action="store_true", help="启动时不全屏")
    p.add_argument("--screen", default=None, help="手动指定屏幕分辨率 如 1920x1080")
    return p.parse_args()


def main():
    args = parse_args()
    cam = Camera(args)

    # 等第一帧
    fid, frame = -1, None
    t0 = time.time()
    while frame is None and time.time() - t0 < 10:
        fid, frame = cam.read(-1, timeout=1.0)
    if frame is None:
        print("取不到图像，退出")
        cam.release()
        return
    time.sleep(1.0)  # 让 cam_fps 测出来，录像时用实测帧率

    det = Detector(args) if args.model else None
    yolo_on = det is not None and not args.no_yolo_on_start
    if det is not None:
        det(frame)  # 预热，第一次推理很慢

    if args.screen:
        sw, sh = [int(v) for v in args.screen.lower().split("x")]
    else:
        sw, sh = screen_size()
    print(f"[Display] 屏幕 {sw}x{sh}")

    win = "Robot Recorder"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    fullscreen = not args.windowed
    if fullscreen:
        cv2.setWindowProperty(win, cv2.WND_PROP_FULLSCREEN, cv2.WINDOW_FULLSCREEN)
    else:
        cv2.resizeWindow(win, sw // 2, sh // 2)

    rec, annot, annot_fid = None, None, -1

    def begin():
        nonlocal rec, annot, annot_fid
        rec, annot = start_recording(cam, frame, args, (sw, sh), annotate=det is not None)
        annot_fid = last_id
        cam.recorder = rec          # 相机线程开始把原始帧送去写盘
        try:
            cv2.setWindowTitle(win, "● REC - Robot Recorder")
        except Exception:
            pass

    def end():
        nonlocal rec, annot
        cam.recorder = None
        if rec is not None:
            rec.close()
        if annot is not None:
            annot.close()
        rec = annot = None
        try:
            cv2.setWindowTitle(win, "Robot Recorder")
        except Exception:
            pass

    last_id = fid
    if args.record_on_start:
        begin()

    n_det, infer_ms, disp_fps = 0, 0.0, 0.0
    t_prev = time.perf_counter()
    try:
        while True:
            fid, frame = cam.read(last_id, timeout=1.0)
            if frame is None or fid == last_id:
                continue
            last_id = fid

            if yolo_on:
                vis, n_det, infer_ms = det(frame)
            else:
                vis = frame

            now = time.perf_counter()
            dt = now - t_prev
            t_prev = now
            disp_fps = 1 / dt if disp_fps == 0 else 0.9 * disp_fps + 0.1 / dt

            canvas, x0, _ = fit_to_screen(vis, sw, sh)
            h, w = frame.shape[:2]
            lines = [
                (f"Camera {w}x{h}  {cam.cam_fps:4.1f} fps   Display {disp_fps:4.1f} fps", (0, 255, 0)),
                (cam.exposure_text() + f"  Bright {cv2.cvtColor(frame[::8, ::8], cv2.COLOR_BGR2GRAY).mean():.0f}",
                 (255, 200, 0)),
            ]
            if det is None:
                lines.append(("YOLO: no model (--model)", (150, 150, 150)))
            elif yolo_on:
                color = (0, 255, 0) if n_det > 0 else (0, 0, 255)
                lines.append((f"YOLO ON  detections {n_det}  {infer_ms:.0f} ms", color))
            else:
                lines.append(("YOLO OFF  (y)", (150, 150, 150)))
            draw_hud(canvas, x0, {"lines": lines, "rec": rec})
            cv2.imshow(win, canvas)

            # ---- 识别结果视频 ----
            if annot is not None:
                if args.annot_video == "screen":
                    out_img = canvas
                else:
                    out_img = overlay_info(vis.copy(), n_det, infer_ms, yolo_on)
                # YOLO 比相机慢时，中间没处理的相机帧用同一张结果补上，
                # 这样识别视频的帧数/时长和原始视频一致，播放速度正常
                n_rep = max(1, fid - annot_fid)
                annot_fid = fid
                for _ in range(min(n_rep, 30)):
                    annot.push(out_img)

            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
            elif key in (ord(" "), ord("v")):
                if rec is None:
                    begin()
                else:
                    end()
            elif key == ord("c"):
                os.makedirs(args.out, exist_ok=True)
                p = os.path.join(args.out, f"{args.prefix}_{datetime.now():%Y%m%d_%H%M%S_%f}.png")
                cv2.imwrite(p, frame)  # 原始画面，不含识别结果
                print(f"[Snap] {p}")
            elif key == ord("y") and det is not None:
                yolo_on = not yolo_on
            elif key == ord("f"):
                fullscreen = not fullscreen
                cv2.setWindowProperty(win, cv2.WND_PROP_FULLSCREEN,
                                      cv2.WINDOW_FULLSCREEN if fullscreen else cv2.WINDOW_NORMAL)
            elif key == ord("["):
                cam.adjust_exposure(0.8)
            elif key == ord("]"):
                cam.adjust_exposure(1.25)
            elif key == ord("-"):
                cam.adjust_gain(-4)
            elif key == ord("="):
                cam.adjust_gain(4)
            elif key == ord("e"):
                cam.toggle_auto()
    except KeyboardInterrupt:
        print("\nCtrl+C")
    finally:
        end()
        cam.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
