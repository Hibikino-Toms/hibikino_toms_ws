"""Read-only D405 + existing YOLO decoding, and lossless ROS frame bundle bridge."""
import json
import time
from types import SimpleNamespace
import numpy as np
from .data import Frame, plain


class Detector:
    def __init__(self,cfg,config_path):
        from ultralytics import YOLO
        from vision_pkg.modules.image_servo import resolve_weights
        self.cfg=cfg
        weights=resolve_weights(config_path,cfg['weights'])
        self.model=YOLO(str(weights))
        self.confidence=float(cfg['confidence'])
        override=cfg.get('peduncle_confidence')
        self.peduncle_confidence=self.confidence if override is None else float(override)
        names=self.model.names
        items=names.items() if isinstance(names,dict) else enumerate(names)
        self.peduncle_ids=[int(k) for k,name in items if str(name).strip().casefold()=='peduncle']
        # A model without peduncle still supports HSV-based method B.
        self.prediction_confidence=(min(self.confidence,self.peduncle_confidence)
                                    if self.peduncle_ids else self.confidence)
        self.metadata=dict(weights=str(weights),task=self.model.task,names=names,
            confidence=self.confidence,peduncle_confidence=self.peduncle_confidence,
            prediction_confidence=self.prediction_confidence,peduncle_class_ids=self.peduncle_ids)

    def predict(self,image):
        from vision_pkg.vison_sevice_realtime import RealtimeTomatoDetector
        cfg=self.cfg; device=cfg['device']
        if device=='auto':
            import torch
            device=0 if torch.cuda.is_available() else 'cpu'
        start=time.perf_counter()
        result=self.model.predict(image,imgsz=cfg['image_size'],conf=self.prediction_confidence,
                                  iou=cfg['iou'],device=device,verbose=False)[0]
        if self.peduncle_ids and result.boxes is not None and self.peduncle_confidence!=self.confidence:
            import torch
            thresholds=torch.full_like(result.boxes.conf,self.confidence)
            for ident in self.peduncle_ids:
                thresholds[result.boxes.cls==ident]=self.peduncle_confidence
            # Apply the same indices to boxes AND masks before decoding and
            # deduplication; low-confidence tomatoes cannot suppress valid ones.
            result=result[result.boxes.conf>=thresholds]
        shim=SimpleNamespace(height=image.shape[0],width=image.shape[1],
            display_classes=['tomato','peduncle','main-stem'],duplicate_cfg={'enabled':True})
        detections=RealtimeTomatoDetector._display_detections(shim,result)
        return detections,time.perf_counter()-start


class CameraSource:
    def __init__(self,cfg,config_path,inference=True):
        import pyrealsense2 as rs
        self.rs=rs; self.pipeline=rs.pipeline(); camera=cfg['camera']
        config=rs.config(); config.enable_device(camera['serial'])
        config.enable_stream(rs.stream.color,camera['width'],camera['height'],rs.format.bgr8,camera['fps'])
        config.enable_stream(rs.stream.depth,camera['width'],camera['height'],rs.format.z16,camera['fps'])
        self.detector=Detector(cfg['detector'],config_path) if inference else None
        context=rs.context()
        matches=[d for d in context.query_devices() if d.get_info(rs.camera_info.serial_number)==camera['serial']]
        if len(matches)!=1:raise RuntimeError('Configured D405 serial not uniquely present')
        for sensor in matches[0].query_sensors():
            if sensor.supports(rs.option.global_time_enabled):sensor.set_option(rs.option.global_time_enabled,1)
        profile=self.pipeline.start(config)
        self.scale=profile.get_device().first_depth_sensor().get_depth_scale()
        self.align=rs.align(rs.stream.color); self.intr=None
        self.counter=0

    def capture(self):
        rs=self.rs
        frames=self.pipeline.wait_for_frames(500)
        aligned=self.align.process(frames); color=aligned.get_color_frame(); depth=aligned.get_depth_frame()
        if not color or not depth:return None
        if color.get_frame_timestamp_domain() not in (rs.timestamp_domain.global_time,rs.timestamp_domain.system_time):return None
        stamp=color.get_timestamp()*.001
        from vision_pkg.cutting.camera import CameraModel
        if self.intr is None:self.intr=CameraModel(color.profile.as_video_stream_profile().intrinsics)
        rgb=np.asanyarray(color.get_data()).copy(); dep=np.asanyarray(depth.get_data()).astype(np.float32)*self.scale
        dep[dep<=0]=np.nan
        detections,elapsed=self.detector.predict(rgb) if self.detector else ([],0.)
        self.counter+=1
        return Frame(rgb,dep,self.intr,np.eye(4),stamp,detections,'d405_color_optical',0.,False,
            dict(inference_sec=elapsed,model=self.detector.metadata if self.detector else {},
                 registered_pose=False,camera_serial='230322272057'))

    def close(self):self.pipeline.stop()


def _encode_detections(detections, *, include_holes=False):
    import cv2

    mode = cv2.RETR_LIST if include_holes else cv2.RETR_EXTERNAL
    encoded = []
    for detection in detections:
        item = {key: plain(value) for key, value in detection.items() if key != 'mask'}
        mask = detection.get('mask')
        if mask is not None:
            contours, _ = cv2.findContours(mask.astype(np.uint8), mode, cv2.CHAIN_APPROX_SIMPLE)
            item['polygons'] = [contour[:, 0].tolist() for contour in contours]
        encoded.append(item)
    return encoded


class D435PreviewPublisher:
    """Publish synchronized raw color and masks for standalone D435 replay."""

    def __init__(self, node):
        from cv_bridge import CvBridge
        from sensor_msgs.msg import Image
        from std_msgs.msg import String

        self.rgb = node.create_publisher(Image, '/vision/d435/rgb', 1)
        self.packet = node.create_publisher(String, '/vision/d435/detections', 1)
        self.bridge = CvBridge()

    def publish(self, image, capture_ns, detections):
        from builtin_interfaces.msg import Time
        from std_msgs.msg import Header, String

        rgb_requested = self.rgb.get_subscription_count() > 0
        masks_requested = self.packet.get_subscription_count() > 0
        if not (rgb_requested or masks_requested):
            return

        sec, nanosec = divmod(capture_ns, 1_000_000_000)
        frame_id = 'd435_color_optical'
        if rgb_requested:
            rgb = self.bridge.cv2_to_imgmsg(image, 'bgr8')
            rgb.header = Header(stamp=Time(sec=sec, nanosec=nanosec), frame_id=frame_id)
            self.rgb.publish(rgb)
        if masks_requested:
            packet = dict(sec=sec, nanosec=nanosec, frame_id=frame_id,
                          width=image.shape[1], height=image.shape[0],
                          detections=_encode_detections(detections, include_holes=True))
            self.packet.publish(String(data=json.dumps(packet, allow_nan=False)))


class ObservationPublisher:
    """Optional realtime-detector side channel; owns no camera and no motor.

    All components have identical capture stamps. Consumers require the packet
    plus RGB, depth and CameraInfo; unmatched components are never combined.
    """
    def __init__(self,node):
        from sensor_msgs.msg import Image,CameraInfo
        from std_msgs.msg import String
        self.rgb=node.create_publisher(Image,'/harvest_hook/input/rgb',1)
        self.depth=node.create_publisher(Image,'/harvest_hook/input/depth',1)
        self.info=node.create_publisher(CameraInfo,'/harvest_hook/input/camera_info',1)
        self.packet=node.create_publisher(String,'/harvest_hook/input/detections',1)
        from cv_bridge import CvBridge
        self.bridge=CvBridge()

    def publish(self,image,depth_m,intr,stamp,detections,synthetic=False,patrol=None):
        from sensor_msgs.msg import CameraInfo
        from std_msgs.msg import String
        from std_msgs.msg import Header
        from builtin_interfaces.msg import Time
        header=Header(stamp=Time(sec=int(stamp),nanosec=int((stamp-int(stamp))*1e9)),frame_id='d405_color_optical')
        rgb=self.bridge.cv2_to_imgmsg(image,'bgr8');rgb.header=header
        depth=self.bridge.cv2_to_imgmsg(np.asarray(depth_m,np.float32),'32FC1');depth.header=header
        info=CameraInfo(header=header,width=image.shape[1],height=image.shape[0])
        info.k=[intr.fx,0.,intr.ppx,0.,intr.fy,intr.ppy,0.,0.,1.]
        # Keep SDK distortion enum explicit in packet; not all RealSense inverse
        # Brown models have a ROS CameraInfo distortion_model equivalent.
        packet=dict(sec=header.stamp.sec,nanosec=header.stamp.nanosec,frame_id=header.frame_id,
            synthetic=bool(synthetic),
            detections=_encode_detections(detections),
            distortion=dict(model=str(intr.model),coeffs=list(intr.coeffs)))
        if patrol is not None:
            packet['patrol'] = patrol
        self.rgb.publish(rgb);self.depth.publish(depth);self.info.publish(info)
        self.packet.publish(String(data=json.dumps(packet,allow_nan=False)))
