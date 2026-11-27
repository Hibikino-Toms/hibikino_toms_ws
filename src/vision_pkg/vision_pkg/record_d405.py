"""Record D405 RGB to MP4 without starting ROS or actuator nodes."""
import argparse
from datetime import datetime
from pathlib import Path
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, help='MP4 path (default: recordings/d405_<timestamp>.mp4)')
    parser.add_argument('--serial', help='D405 serial; required only when multiple D405s are connected')
    parser.add_argument('--fps', type=int, choices=(5, 15, 30, 60, 90), default=30)
    parser.add_argument('--exposure', type=float, help='Manual exposure in microseconds; omit for auto exposure')
    parser.add_argument('--gain', type=float, help='Manual gain with --exposure (default: 16)')
    parser.add_argument('--duration', type=float, help='Recording seconds; omit to stop with q / Ctrl+C')
    parser.add_argument('--no-preview', action='store_true')
    args = parser.parse_args()
    if args.gain is not None and args.exposure is None:
        parser.error('--gain requires --exposure')
    if args.duration is not None and not 0 < args.duration < float('inf'):
        parser.error('--duration must be a positive finite number')
    output = (args.output or Path('recordings') / datetime.now().strftime('d405_%Y%m%d_%H%M%S_%f.mp4')).expanduser().resolve()
    if output.suffix.lower() != '.mp4':
        parser.error('--output must end with .mp4')
    if output.exists():
        parser.error(f'Output already exists: {output}')

    import cv2
    import numpy as np
    import pyrealsense2 as rs

    devices = [d for d in rs.context().query_devices()
               if 'D405' in d.get_info(rs.camera_info.name)
               and (args.serial is None or d.get_info(rs.camera_info.serial_number) == args.serial)]
    if len(devices) != 1:
        parser.error(f'Expected one D405, found {len(devices)}; check USB connection / --serial')
    serial = devices[0].get_info(rs.camera_info.serial_number)
    pipeline = rs.pipeline()
    config = rs.config()
    config.enable_device(serial)
    config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, args.fps)
    writer = None
    started = False
    count = 0
    begin = None
    window = 'D405 recording - q / Esc: save and exit'
    try:
        profile = pipeline.start(config)
        started = True
        # D405 color and depth share the Stereo Module exposure controls.
        sensor = next(s for s in profile.get_device().query_sensors()
                      if s.supports(rs.option.exposure)
                      and any(p.stream_type() == rs.stream.color for p in s.get_stream_profiles()))
        if args.exposure is None:
            sensor.set_option(rs.option.enable_auto_exposure, 1)
        else:
            manual = ((rs.option.exposure, args.exposure),
                      (rs.option.gain, 16 if args.gain is None else args.gain))
            for option, value in manual:
                limits = sensor.get_option_range(option)
                if not limits.min <= value <= limits.max:
                    parser.error(f'{option}: expected {limits.min}..{limits.max}, got {value}')
            sensor.set_option(rs.option.enable_auto_exposure, 0)
            for option, value in manual:
                sensor.set_option(option, value)
        # Let exposure changes settle before writing the first frame.
        for _ in range(15):
            pipeline.wait_for_frames(5000)
        print(f'Auto exposure: {bool(sensor.get_option(rs.option.enable_auto_exposure))}; '
              f'exposure: {sensor.get_option(rs.option.exposure):g} us; '
              f'gain: {sensor.get_option(rs.option.gain):g}', flush=True)
        output.parent.mkdir(parents=True, exist_ok=True)
        writer = cv2.VideoWriter(str(output), cv2.VideoWriter_fourcc(*'mp4v'), args.fps, (640, 480))
        if not writer.isOpened():
            raise RuntimeError(f'Cannot open MP4 encoder: {output}')
        if not args.no_preview:
            cv2.namedWindow(window, cv2.WINDOW_AUTOSIZE)
        print(f'Recording D405 {serial}: 640x480 / {args.fps} fps\n{output}', flush=True)
        print('Press q / Esc in the preview, or Ctrl+C in the terminal, to save and exit.', flush=True)
        begin = time.monotonic()
        while args.duration is None or time.monotonic() - begin < args.duration:
            frames = pipeline.wait_for_frames(5000)
            color = frames.get_color_frame()
            if not color:
                continue
            image = np.asanyarray(color.get_data())
            writer.write(image)
            count += 1
            if not args.no_preview:
                preview = image.copy()
                cv2.putText(preview, f'REC {time.monotonic() - begin:.1f}s', (12, 28),
                            cv2.FONT_HERSHEY_SIMPLEX, .7, (0, 0, 255), 2)
                cv2.imshow(window, preview)
                if cv2.waitKey(1) & 0xff in (ord('q'), 27):
                    break
                if cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:
                    break
    except KeyboardInterrupt:
        pass
    finally:
        # Finalize the MP4 even if camera capture fails or the operator interrupts.
        if writer is not None:
            writer.release()
        if started:
            pipeline.stop()
        if not args.no_preview:
            cv2.destroyAllWindows()
        if count:
            elapsed = time.monotonic() - begin
            print(f'Saved: {output}\nFrames: {count}; video: {count / args.fps:.2f}s; elapsed: {elapsed:.2f}s', flush=True)
            if count / elapsed < args.fps * .9:
                print('Warning: capture was slower than the MP4 frame rate; playback will be faster than real time.')
        elif writer is not None:
            print(f'No frames recorded: {output}', flush=True)


if __name__ == '__main__':
    main()
