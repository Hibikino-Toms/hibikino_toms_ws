"""Optional patrol contract; inference and camera remain in the realtime node."""
import json
import math
import time
import uuid

import numpy as np
import cv2
from std_msgs.msg import String
from .cluster_observer import ClusterObserver
from .image_servo import ImageServo, robust_depth_diagnostics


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
        self.observer = ClusterObserver(
            self.cfg['clusters'], node.width, node.height,
            detection_window_sec=self.cfg['selection'].get('detection_window_sec', 2.0),
        )
        self.command=None
        self.applied=None
        self.owner=None
        self.selected=None
        self.z=None
        self.goal=None
        self.current=None
        self.allow=False
        self.approach_cycle=None
        self.scene_pub=node.create_publisher(String,'/patrol/scene',1)
        self.goal_pub=node.create_publisher(String,'/patrol/visual_command',1)
        self.key_pub=node.create_publisher(String,'/patrol/key',1)
        self.command_sub=node.create_subscription(String,'/patrol/command',self.receive,1)
        self.phase=None
        self.state_sub=node.create_subscription(String,'/patrol/state',self.receive_state,1)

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
                    or not d['session'] or d['mode'] not in ('RETURN','EXPLORE','APPROACH','HOLD','STOP','VIEW','GRAB')
                    or type(d['cycle']) is not int or type(d['request']) is not int
                    or d['cycle']<0 or d['request']<0
                    or not math.isfinite(d['stamp']) or not -.05<=now-d['stamp']<=.5):
                return
            if self.owner is not None and d['session']!=self.owner:
                return
            if self.command and (d['request']<self.command[0]['request'] or d['cycle']<self.command[0]['cycle']
                                 or d['stamp']<=self.command[0]['stamp']):
                return
            if self.command and d['request']==self.command[0]['request'] and any(
                    d.get(k)!=self.command[0].get(k) for k in ('mode','cycle','target_id','tracker_boot')):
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
            if d.get('target_id') is None:
                self.observer.unlock()
            elif self.observer.locked is None:
                if not self.observer.lock(int(d['target_id'])):
                    return False
            elif self.observer.locked['id']!=d['target_id']:
                return False
            if d['mode']=='APPROACH' and self.approach_cycle!=(d['session'],d['cycle']):
                self.node.servo=ImageServo(self.node.target_cfg,self.node.width,self.node.height)
                self.node.last_capture=None
                self.approach_cycle=(d['session'],d['cycle'])
            self.applied=token
        self.current=d
        self.allow=d['mode']=='APPROACH' and self.observer.locked is not None
        return self.allow

    def select(self,detections,depth_image,stamp,age):
        node=self.node
        fresh=-.02<=age<=node.target_cfg['observation_max_age_sec']
        if not fresh:
            self.selected=None
            return None
        use_depth = (self.observer.locked is not None and self.current is not None
                     and self.current['mode'] in ('APPROACH', 'HOLD', 'VIEW', 'GRAB'))
        if use_depth:
            for d in detections:
                d['depth_diagnostics'] = robust_depth_diagnostics(
                    depth_image, d.get('mask'), d['center'], node.depth_scale, node.target_cfg)
                d['depth_m'] = d['depth_diagnostics']['depth_m']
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
                d.update(stamp=stamp,goal=self.goal,z=self.z)
                depth=None if self.selected is None else self.selected.get('depth_m')
                distance=self.node.servo.distance
                d['final_alignment']=bool(self.node.servo.depth_control_ready and depth is not None
                    and distance is not None and abs(depth-distance)<=self.cfg['arrival']['distance_m']*
                        self.cfg['arrival']['exit_multiplier'])
                if self.goal is not None or self.z is not None:
                    self.goal_pub.publish(String(data=json.dumps(d,allow_nan=False)))
        self.publish_scene(stamp)
