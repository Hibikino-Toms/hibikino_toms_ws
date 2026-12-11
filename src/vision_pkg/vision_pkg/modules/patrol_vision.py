"""Optional patrol contract; inference and camera remain in the realtime node."""
import json
import math
import time
import uuid

import numpy as np
import cv2
import pyrealsense2 as rs
from std_msgs.msg import String
from .cluster_observer import ClusterObserver, selection_roi_ratio
from .image_servo import ImageServo, robust_depth, robust_depth_diagnostics, rotation


def draw_scout_roi(image, roi, groups):
    """Draw the patrol selection region and the observed cluster boxes."""
    h, w = image.shape[:2]
    x_min = max(0, min(w - 1, round(float(roi[0]) * w)))
    y_min = max(0, min(h - 1, round(float(roi[1]) * h)))
    x_max = max(x_min, min(w - 1, round(float(roi[2]) * w) - 1))
    y_max = max(y_min, min(h - 1, round(float(roi[3]) * h) - 1))
    cv2.rectangle(image, (x_min, y_min), (x_max, y_max), (255, 180, 0), 2)
    label = "D435 ACCEPT ROI"
    (width, height), baseline = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, .5, 1)
    label_y = max(height + baseline + 3, y_min)
    cv2.rectangle(image, (x_min, label_y - height - baseline - 3),
                  (x_min + width + 6, label_y + baseline), (20, 20, 20), -1)
    cv2.putText(image, label, (x_min + 3, label_y - 2),
                cv2.FONT_HERSHEY_SIMPLEX, .5, (255, 210, 0), 1, cv2.LINE_AA)
    for group in groups:
        x0, y0, x1, y1 = map(int, group["box"])
        cv2.rectangle(image, (x0, y0), (x1, y1), (0, 220, 255), 2)
    cv2.putText(image, "D435 scout", (10, 24),
                cv2.FONT_HERSHEY_SIMPLEX, .6, (0, 220, 255), 2)


class PatrolVision:
    def __init__(self,node,path):
        import yaml
        with open(path,encoding='utf-8') as stream:
            self.cfg=yaml.safe_load(stream)
        # Patrol-only age allowance for the measured 5-6fps Jetson inference.
        # Standalone realtime/legacy paths keep their original configuration.
        recovery=self.cfg.get('recovery',{})
        age=float(recovery.get('observation_max_age_sec',.4))
        sync=float(recovery.get('pose_sync_tolerance_sec',.15))
        if not math.isfinite(age) or not .05<=age<=.5 or not math.isfinite(sync) or not .02<=sync<=.25:
            raise ValueError('invalid patrol observation timing bounds')
        node.target_cfg['observation_max_age_sec']=age
        node.target_cfg['pose_sync_tolerance_sec']=sync
        node.actual_max_age=max(node.actual_max_age,age)
        self.node=node
        self.boot_id=uuid.uuid4().hex
        self.scout_cfg=self.cfg.get('scout_camera',{})
        self.scout_enabled=bool(self.scout_cfg.get('enabled',False)) and bool(
            node.get_parameter('d435_scout_enabled').value)
        detection_window=self.cfg['selection'].get('detection_window_sec',2.0)
        d405_reacquire = float(self.scout_cfg.get('d405_locked_reacquire_sec', 0.0))
        if not math.isfinite(d405_reacquire) or d405_reacquire < 0:
            raise ValueError('scout_camera.d405_locked_reacquire_sec must be finite and nonnegative')
        d405_clusters = self.cfg['clusters']
        if d405_reacquire:
            d405_clusters = dict(d405_clusters, fruit_gate_m=float(self.scout_cfg.get('d405_locked_gate_m', .035)))
        self.observer = ClusterObserver(
            d405_clusters, node.width, node.height,
            detection_window_sec=self.scout_cfg.get('d405_acquire_window_sec',detection_window)
                if self.scout_enabled else detection_window,
            locked_reacquire_sec=d405_reacquire,
        )
        self.scout_pipeline=None
        self.scout_observer=None
        self.scout_intrinsics=None
        self.scout_depth_scale=None
        self.scout_align=None
        self.scout_last_infer=-math.inf
        self.scout_last_capture=0.
        self.scout_boot=uuid.uuid4().hex
        self.scout_selected=None
        self.scout_preview=None
        self.scout_scene_pub=node.create_publisher(String,'/patrol/scout_scene',1)
        if self.scout_enabled:
            self.scout_roi=selection_roi_ratio(self.cfg['selection'], 'd435')
            self._open_scout_camera()
        self.command=None
        self.applied=None
        self.owner=None
        self.selected=None
        self.z=None
        self.goal=None
        self.current=None
        self.allow=False
        self.approach_identity=None
        self.scene_pub=node.create_publisher(String,'/patrol/scene',1)
        self.goal_pub=node.create_publisher(String,'/patrol/visual_command',1)
        self.key_pub=node.create_publisher(String,'/patrol/key',1)
        self.command_sub=node.create_subscription(String,'/patrol/command',self.receive,1)
        self.phase=None
        self.state_sub=node.create_subscription(String,'/patrol/state',self.receive_state,1)

    def _open_scout_camera(self):
        wanted=str(self.scout_cfg['serial_number'])
        try:
            pid=int(str(self.scout_cfg.get('usb_product_id','0b07')),16)
            devices=list(rs.context().query_devices())
        except (RuntimeError,ValueError) as exc:
            raise RuntimeError(f'D435 scout enumeration failed: {exc}') from exc
        matches=[]
        found=[]
        for device in devices:
            serial=(device.get_info(rs.camera_info.serial_number)
                if device.supports(rs.camera_info.serial_number) else '')
            product=(device.get_info(rs.camera_info.product_id)
                if device.supports(rs.camera_info.product_id) else '')
            found.append(f'{product}:{serial}')
            try:
                if int(str(product),16)==pid and serial==wanted:
                    matches.append(device)
            except ValueError:
                continue
        if len(matches)!=1:
            raise RuntimeError(f'Expected one configured D435 {pid:04x}/{wanted}; '
                f'found {len(matches)}. SDK devices={found}')
        config=rs.config()
        config.enable_device(wanted)
        config.enable_stream(rs.stream.color,int(self.scout_cfg['width']),
            int(self.scout_cfg['height']),rs.format.bgr8,int(self.scout_cfg['fps']))
        config.enable_stream(rs.stream.depth,int(self.scout_cfg['width']),
            int(self.scout_cfg['height']),rs.format.z16,int(self.scout_cfg['fps']))
        self.scout_pipeline=rs.pipeline()
        try:
            profile=self.scout_pipeline.start(config)
        except Exception:
            self.scout_pipeline=None
            raise
        self.scout_align=rs.align(rs.stream.color)
        self.scout_intrinsics=rs.video_stream_profile(
            profile.get_stream(rs.stream.color)).get_intrinsics()
        self.scout_depth_scale=profile.get_device().first_depth_sensor().get_depth_scale()
        self.scout_observer=ClusterObserver(self.cfg['clusters'],
            int(self.scout_cfg['width']),int(self.scout_cfg['height']),
            detection_window_sec=self.cfg['selection'].get('detection_window_sec',2.0),
            prefer_recent_tracks=True, allow_vertical_clipping=True)
        self.node.get_logger().info(f"D435 scout opened serial={wanted}, "
            f"{self.scout_intrinsics.width}x{self.scout_intrinsics.height}@{self.scout_cfg['fps']}fps; "
            'shares the realtime YOLO model with D405')

    def stop_scout_camera(self):
        pipeline,self.scout_pipeline=self.scout_pipeline,None
        if pipeline is not None:
            try:
                pipeline.stop()
            except RuntimeError as exc:
                self.node.get_logger().warning(f'D435 stop after disconnect: {exc}')

    def scout_inference_active(self):
        if not self.scout_enabled or self.phase is None:
            return False
        state=self.phase[0]
        phase=state.get('state')
        if phase=='RECOVERING':
            phase=(state.get('recovery') or {}).get('resume_state')
        return phase in ('PATROL','STOPPING_BASE','COARSE_ALIGNMENT','STOPPING_FOR_POSTURE',
                         'PREPARING_SEARCH','READY_TO_START')

    def _scout_pose(self):
        pitch=math.radians(float(self.scout_cfg['mount_pitch_down_deg']))
        yaw=math.radians(float(self.scout_cfg['mount_yaw_deg']))
        cp,sp=math.cos(pitch),math.sin(pitch)
        cy,sy=math.cos(yaw),math.sin(yaw)
        # RealSense optical XYZ (right, down, forward) to tracking_base
        # (right, forward, up), then the configured mounting yaw.
        optical=np.array([[1.,0.,0.],[0.,-sp,cp],[0.,-cp,-sp]])
        yaw_matrix=np.array([[cy,-sy,0.],[sy,cy,0.],[0.,0.,1.]])
        origin=np.asarray(self.scout_cfg['mount_translation_tracking_m'],float).copy()
        if self.scout_cfg.get('moves_with_y_stage',False):
            sample=self.node.y_stage_sample
            if sample is None or time.monotonic()-sample[2]>.5:
                return None
            origin[1]+=sample[1]
        return origin,yaw_matrix@optical

    def process_scout(self):
        """Process D435 frames during scouting and coarse alignment."""
        if self.scout_pipeline is None:
            return
        now=time.monotonic()
        rate=float(self.scout_cfg['inference_rate_hz'])
        if now-self.scout_last_infer<1./rate:
            return
        self.scout_last_infer=now
        try:
            frames=self.scout_pipeline.poll_for_frames()
            if not frames:
                return
            aligned=self.scout_align.process(frames)
            color,depth=aligned.get_color_frame(),aligned.get_depth_frame()
            if not color or not depth:
                return
            domain=color.get_frame_timestamp_domain()
            if domain not in (rs.timestamp_domain.system_time,rs.timestamp_domain.global_time):
                self.node.get_logger().warning('D435 timestamp is not global/system; scout sample withheld',
                    throttle_duration_sec=5.)
                return
            stamp=(color.get_timestamp()/1000.+
                self.node.get_clock().now().nanoseconds/1e9-time.time())
            image=np.asanyarray(color.get_data()).copy()
            depth_image=np.asanyarray(depth.get_data())
            result=self.node.model.predict(source=image,imgsz=self.node.image_size,
                conf=self.node.confidence,iou=self.node.iou,device=self.node.device,
                quantize=16 if self.node.half_precision else None,
                verbose=False)[0]
            displayed=self.node._display_detections(result)
            self.node._annotate_ripeness(image, displayed, camera='d435')
            detections=[d for d in displayed if d.get('class_name','').lower()==self.node.class_name.lower()]
            pose=self._scout_pose()
            metric_count=0
            for detection in detections:
                depth_m=robust_depth(depth_image,detection.get('mask'),detection['center'],
                    self.scout_depth_scale,self.node.target_cfg)
                detection['depth_m']=depth_m
                detection['point_tracking_m']=None
                if depth_m is None or pose is None:
                    continue
                point=rs.rs2_deproject_pixel_to_point(self.scout_intrinsics,
                    [float(detection['center'][0]),float(detection['center'][1])],float(depth_m))
                origin,optical_to_tracking=pose
                world=origin+optical_to_tracking@point
                if np.isfinite(world).all():
                    detection['point_tracking_m']=world.tolist()
                    metric_count+=1
            groups,tracked=self.scout_observer.update(detections,stamp,use_depth=False)
            self.scout_selected=None
            selected_id=(None if self.current is None or
                self.current.get('target_source')!='d435' else self.current.get('target_id'))
            if tracked is not None and tracked['id']==selected_id:
                self.scout_selected=tracked
            for group in [*groups,self.scout_selected]:
                if group is None:
                    continue
                group['normalized_center']=[group['center'][0]/self.scout_observer.width,
                                            group['center'][1]/self.scout_observer.height]
                point=group.get('center_tracking_m')
                group['scout_distance_m']=(None if pose is None or point is None else
                                           float(np.linalg.norm(np.asarray(point)-pose[0])))
            self.scout_last_capture=stamp
            payload=dict(boot_id=self.scout_boot,source='d435',stamp=self.node.get_clock().now().nanoseconds/1e9,
                capture_stamp=stamp,width=self.scout_observer.width,height=self.scout_observer.height,
                session=None if self.current is None else self.current.get('session'),
                cycle=None if self.current is None else self.current.get('cycle'),
                request=None if self.current is None else self.current.get('request'),
                target_pixel=[(self.scout_observer.width-1)/2.,(self.scout_observer.height-1)/2.],
                groups=groups,selected=self.scout_selected,
                selected_id=None if self.scout_selected is None else self.scout_selected['id'],
                valid=bool(pose is not None and -.02<=self.node.get_clock().now().nanoseconds/1e9-stamp<=
                    max(.5,float(self.scout_cfg['frame_timeout_sec']))),
                association_reason=self.scout_observer.reason,
                association_diagnostics=self.scout_observer.association_diagnostics,
                metric_detections=metric_count)
            self.scout_scene_pub.publish(String(data=json.dumps(payload,allow_nan=False)))
            self.node.diag['d435_scout']=dict(stamp=stamp,groups=len(groups),metric_detections=metric_count,
                selected_id=payload['selected_id'],valid=payload['valid'])
            if self.node.show_window or self.node.record_video:
                # Match the exact normalized ROI used by patrol selection so
                # the operator can see which image region is eligible.
                self.node._draw_calyx_exclusions(image)
                draw_scout_roi(image, self.scout_roi, groups)
                self.scout_preview=image
        except Exception as exc:
            self.node.get_logger().warning(f'D435 scout frame rejected: {type(exc).__name__}: {exc}',
                throttle_duration_sec=3.)

    def receive_state(self,msg):
        try:
            state=json.loads(msg.data)
            if -.05<=self.node.get_clock().now().nanoseconds/1e9-state['stamp']<=.5:
                self.phase=(state,time.monotonic())
        except (ValueError,KeyError,TypeError):
            return

    def draw(self,image):
        if self.phase is None or time.monotonic()-self.phase[1]>.6:
            return
        s=self.phase[0]
        if not s.get('hook_enabled'):
            return
        state=s['state']
        if state=='RECOVERING':
            r=s.get('recovery') or {}
            label=f"RECOVERING: {r.get('reason','')} | {r.get('elapsed_sec',0):.1f}s | Space=stop"
        elif state=='RECOVERY_REQUIRED':
            label='RECOVERY NEEDS OPERATOR | r = clear to IDLE; s = explicit restart'
        elif state=='HOLD':
            label='HOLD: click fruit in Hook observation window; h = observe'
        elif state=='HOOK_CONFIRMED':
            label='AIM CONFIRMED (observation only) | c = RETURNING'
        elif state=='HOOK_OBSERVING':
            p=s.get('hook_progress') or {}
            label=f"HOOK CAPTURE {s['hook_angle_deg']:+.0f}deg: {p.get('elapsed_sec',0):.1f}s samples={p.get('count',0)}"
        elif state=='HOOK_MOVING':
            label=f"HOOK VIEW {s['hook_angle_deg']:+.0f}deg | XY orbit; Y/Z held"
        elif state=='HOOK_FAILED':
            label='NO CONSISTENT AIM | b = return without aim | Space = stop'
        else:
            return
        y=image.shape[0]-34
        cv2.rectangle(image,(0,y),(image.shape[1],image.shape[0]),(20,20,20),-1)
        cv2.putText(image,label,(5,y+22),cv2.FONT_HERSHEY_SIMPLEX,.44,
            (0,255,0) if state=='HOOK_CONFIRMED' else (0,210,255),1)

    def receive(self,msg):
        try:
            d=json.loads(msg.data)
            now=self.node.get_clock().now().nanoseconds/1e9
            if (d['vision_boot']!=self.boot_id or not isinstance(d['session'],str)
                    or not d['session'] or d['mode'] not in ('RETURN','EXPLORE','APPROACH','HOLD','STOP','VIEW','GRAB','COARSE')
                    or type(d['cycle']) is not int or type(d['request']) is not int
                    or d['cycle']<0 or d['request']<0
                    or (d.get('target_fruit_id') is not None and
                        (type(d['target_fruit_id']) is not int or d['target_fruit_id'] <= 0))
                    or d.get('target_source','none') not in ('none','d435','d405')
                    or not math.isfinite(d['stamp']) or not -.05<=now-d['stamp']<=.5):
                return
            if self.owner is not None and d['session']!=self.owner:
                return
            if self.command and (d['request']<self.command[0]['request'] or d['cycle']<self.command[0]['cycle']
                                 or d['stamp']<=self.command[0]['stamp']):
                return
            if self.command and d['request']==self.command[0]['request'] and any(
                    d.get(k)!=self.command[0].get(k) for k in (
                        'mode','cycle','target_id','target_fruit_id','target_source','tracker_boot')):
                return
            self.owner=d['session']
            self.command=(d,time.monotonic())
        except (KeyError,TypeError,ValueError):
            return

    def begin(self):
        self.goal=self.z=None
        self.selected=None
        self.current=None
        self.allow=False
        if self.command is None or time.monotonic()-self.command[1]>self.cfg['mechanism']['command_lease_sec']:
            return False
        d=self.command[0]
        token=(d['session'],d['cycle'],d['request'])
        if token!=self.applied:
            source=d.get('target_source','none')
            if source=='d435':
                self.observer.unlock()
                if self.scout_observer is None or d.get('target_id') is None:
                    return False
                if (self.scout_observer.locked is None
                        or self.scout_observer.locked['id']!=d['target_id']):
                    if not self.scout_observer.lock(int(d['target_id'])):
                        # Keep publishing fresh raw groups for stopped-base
                        # reassociation even if this request's image ID expired.
                        self.current=d
                        return False
            elif source=='d405':
                if self.scout_observer is not None:
                    self.scout_observer.unlock()
                target_id, fruit_id = d.get('target_id'), d.get('target_fruit_id')
                locked = self.observer.locked
                if target_id is None:
                    self.observer.unlock()
                elif locked is None:
                    if not self.observer.lock(target_id, fruit_id):
                        return False
                elif (locked['id'] != target_id or
                      (fruit_id is not None and locked['anchors'] != {fruit_id})):
                    if d['mode'] != 'HOLD' or fruit_id is None or not self.observer.lock(target_id, fruit_id):
                        return False
            else:
                self.observer.unlock()
                if self.scout_observer is not None:
                    self.scout_observer.unlock()
            identity = (d['session'], d['cycle'], d.get('target_id'), d.get('target_fruit_id'))
            if d['mode']=='APPROACH' and self.approach_identity != identity:
                previous = self.node.servo
                servo = ImageServo(self.node.target_cfg,self.node.width,self.node.height)
                if self.approach_identity is not None and self.approach_identity[:2] == identity[:2]:
                    # Fresh depth must confirm the new fruit. Keep the same truss's blind travel budget.
                    servo.blind_started = previous.blind_started
                    servo.blind_previous_pose = previous.blind_previous_pose
                    servo.blind_travel = previous.blind_travel
                    servo.close_depth_seen = previous.close_depth_seen
                self.node.servo = servo
                self.node.last_capture=None
                self.approach_identity=identity
            self.applied=token
        self.current=d
        self.allow=d['mode']=='APPROACH' and self.observer.locked is not None
        return self.allow

    def select(self,detections,depth_image,stamp,age,pose=None):
        node=self.node
        fresh=-.02<=age<=node.target_cfg['observation_max_age_sec']
        if not fresh:
            self.selected=None
            return None
        use_depth = (self.observer.locked is not None and self.current is not None
                     and self.current['mode'] in ('APPROACH', 'HOLD', 'VIEW', 'GRAB'))
        # Seed metric identities before the supervisor locks the first D405 group.
        use_metric = self.observer.locked_reacquire_sec > 0
        z_sample = None
        if use_metric and pose is not None and depth_image is not None:
            z_sample = min(node.pose_z_history, key=lambda p: abs(p[0]-stamp), default=None)
        if z_sample is not None and abs(z_sample[0]-stamp) <= node.target_cfg['pose_sync_tolerance_sec']:
            origin = (np.r_[pose[:2], z_sample[1]] +
                      rotation(pose[2]-node.servo.reference) @ node.camera_to_ee[:3, 3])
            optical_rotation = node.servo.camera_rotation(pose[2])
            origin += optical_rotation[:, 0] * node.target_cfg.get('camera_depth_origin_x_m', 0.0)
        else:
            origin = None
        if use_depth or origin is not None:
            for d in detections:
                d['depth_diagnostics'] = robust_depth_diagnostics(
                    depth_image, d.get('mask'), d['center'], node.depth_scale, node.target_cfg)
                d['depth_m'] = d['depth_diagnostics']['depth_m']
                if origin is not None and d['depth_m'] is not None:
                    point = rs.rs2_deproject_pixel_to_point(
                        node.color_intrinsics, list(map(float, d['center'])), float(d['depth_m']))
                    d['point_tracking_m'] = (origin + optical_rotation @ point).tolist()
        _, selected = self.observer.update(detections, stamp, use_depth=use_depth)
        self.selected=selected
        if selected is None:
            return None
        proxy=self.observer.proxy(selected)
        node.diag.update(target_cluster_id=selected['id'],cluster_members=selected['members'],
            cluster_grouping=selected['grouping'],depth_m=selected['depth_m'],
            pixel_error=(np.array(selected['center'])-node.servo.pixel).tolist(),
            center_source='visual_group_centroid')
        node.servo.track=proxy
        node.servo.track_id=selected['id']
        node.servo.seen=stamp
        return proxy

    def publish_scene(self,stamp):
        node=self.node
        selected=self.selected
        groups=list(self.observer.groups.values())
        for group in groups:
            group['normalized_center']=[group['center'][0]/node.width,group['center'][1]/node.height]
        gap=node.diag.get('pose_gap_sec')
        valid=bool(selected is not None and self.observer.reason=='locked' and node.ready
            and gap is not None and gap<=node.target_cfg['pose_sync_tolerance_sec']
            and -.02<=node.get_clock().now().nanoseconds/1e9-stamp<=node.target_cfg['observation_max_age_sec'])
        payload=dict(boot_id=self.boot_id,epoch=self.observer.epoch,
            stamp=node.get_clock().now().nanoseconds/1e9,capture_stamp=stamp,
            session=self.owner,cycle=None if self.current is None else self.current['cycle'],
            request=None if self.current is None else self.current['request'],
            width=node.width,height=node.height,target_pixel=node.servo.pixel.tolist(),
            groups=groups,selected=selected,association_reason=self.observer.reason,
            association_diagnostics=self.observer.association_diagnostics,
            selected_id=None if selected is None else selected['id'],
            valid=valid,
            pixel_error=None if selected is None else (np.array(selected['center'])-node.servo.pixel).tolist(),
            depth_m=None if selected is None else selected['depth_m'],desired_distance_m=node.servo.distance,
            depth_control_ready=node.servo.depth_control_ready,
            approach_mode=node.servo.approach_mode,approach_fault=node.servo.approach_fault,
            blind_travel_m=node.servo.blind_travel,reason=node.diag.get('reason'),
            processing_sec=node.diag.get('processing_sec'),pose_gap_sec=node.diag.get('pose_gap_sec'))
        self.scene_pub.publish(String(data=json.dumps(payload,allow_nan=False)))

    def synthetic_frame(self):
        """Fixed metric fruit points reprojected from the moving measured FK."""
        node=self.node
        stamp=node.get_clock().now().nanoseconds/1e9
        image=np.full((node.height,node.width,3),35,np.uint8)
        depth=np.zeros((node.height,node.width),np.uint16)
        if not node.pose_history or not node.ready:
            return image,depth,[],stamp
        pose=node.pose_history[-1][1]
        r=node.servo.camera_rotation(pose[2])
        from .image_servo import rotation
        origin=np.r_[pose[:2],node.actual_z_m]+rotation(pose[2]-node.servo.reference)@node.camera_to_ee[:3,3]
        if not hasattr(self,'sim_world_points'):
            points=self.cfg.get('simulation',{}).get('targets_camera_m',[[.025,-.025,.25]])
            self.sim_world_points=[origin+r@np.asarray(point,float) for point in points]
        detections=[]
        c=node.color_intrinsics
        for world in self.sim_world_points:
            p=r.T@(world-origin)
            if p[2]<=0:
                continue
            u,v=c.fx*p[0]/p[2]+c.ppx,c.fy*p[1]/p[2]+c.ppy
            radius=max(3,round(c.fx*.008/p[2]))
            if not radius<=u<node.width-radius or not radius<=v<node.height-radius:
                continue
            mask=np.zeros(depth.shape,np.uint8)
            cv2.circle(mask,(round(u),round(v)),radius,1,-1)
            mask=mask.astype(bool)
            depth_limit=self.cfg.get('simulation',{}).get('depth_available_below_m')
            if depth_limit is None or p[2]<=depth_limit:
                depth[mask]=round(p[2]/node.depth_scale)
            image[mask]=(0,0,220)
            detections.append(dict(center=[float(u),float(v)],box=[u-radius,v-radius,u+radius,v+radius],
                confidence=.99,mask=mask,center_source='synthetic_mask',class_name='tomato',class_id=0))
        return image,depth,detections,stamp

    def finish(self,stamp):
        if self.allow and self.current is not None and self.command is not None:
            # Recheck the live lease and token after inference; an intervening
            # stop/return cannot emit one last goal from the old observation.
            if (time.monotonic()-self.command[1]<=self.cfg['mechanism']['command_lease_sec'] and
                    self.command[0]['request']==self.current['request']):
                d={k:self.current[k] for k in ('session','cycle','request','target_id','tracker_boot','vision_boot')}
                d['target_source']=self.current.get('target_source','none')
                d.update(stamp=stamp,goal=self.goal,z=self.z)
                depth=None if self.selected is None else self.selected.get('depth_m')
                distance=self.node.servo.distance
                d['final_alignment']=bool(self.node.servo.depth_control_ready and depth is not None
                    and distance is not None and abs(depth-distance)<=self.cfg['arrival']['distance_m']*
                        self.cfg['arrival']['exit_multiplier'])
                if self.goal is not None or self.z is not None:
                    self.goal_pub.publish(String(data=json.dumps(d,allow_nan=False)))
        self.publish_scene(stamp)
