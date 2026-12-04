"""Single read-only observation node. No actuator publishers/clients/serial I/O."""
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
from collections import OrderedDict
import json
import time
import signal
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from ament_index_python.packages import get_package_share_directory
from std_msgs.msg import String,Header
from sensor_msgs.msg import Image,CameraInfo,PointCloud2
from geometry_msgs.msg import Point,PoseStamped
from visualization_msgs.msg import Marker,MarkerArray
from sensor_msgs_py import point_cloud2
from cv_bridge import CvBridge
import tf2_ros
from scipy.spatial.transform import Rotation
from .data import Frame,load_frame,settings,plain,save_frame
from .pipeline import Pipeline


class HookObserver(Node):
    def __init__(self):
        super().__init__('hook_observer')
        default=Path(get_package_share_directory('vision_pkg'))/'config/hook_observation.yaml'
        for key,value in dict(config_file=str(default),source='dataset',dataset='',show_window=True,
                fixed_frame='hook_map',camera_frame='d405_color_optical',save_directory='',
                allow_camera_local=True,use_detector=False,selection_pixel='',mission_config='').items():self.declare_parameter(key,value)
        self.path=Path(self.get_parameter('config_file').value).resolve();self.cfg=settings(self.path)
        self.pipeline=Pipeline(self.cfg);self.bridge=CvBridge()
        self.source=self.get_parameter('source').value
        if self.source not in ('camera','dataset','ros'):raise ValueError('source must be camera, dataset, or ros')
        selection=self.get_parameter('selection_pixel').value.strip()
        if selection:
            if self.source!='dataset':raise ValueError('selection_pixel is only for explicit saved-dataset replay')
            uv=[float(v) for v in selection.split(',')]
            if len(uv)!=2 or not np.isfinite(uv).all():raise ValueError('selection_pixel must be u,v')
            self.pipeline.select(*uv)
        self.window=self.get_parameter('show_window').value
        self.last_frame=None
        self.last_output_monotonic=0.
        self.save_directory=self.get_parameter('save_directory').value
        self.saved=0;self.image=None;self.last_result=None;self.frames=None;self.index=0
        self.cache=OrderedDict();self.pending_frame=None;self.camera=None
        self.executor_pool=ThreadPoolExecutor(max_workers=1);self.job=None
        self.pub=self.create_publisher(String,'/harvest_hook/diagnostics',1)
        self.result_pub=self.create_publisher(String,'/harvest_hook/result',1)
        self.view_pub=self.create_publisher(String,'/harvest_hook/view_request',1)
        self.overlay_pub=self.create_publisher(Image,'/harvest_hook/overlay',1)
        self.cloud_pub=self.create_publisher(PointCloud2,'/harvest_hook/cloud',1)
        self.marker_pub=self.create_publisher(MarkerArray,'/harvest_hook/markers',1)
        self.pose_pub=self.create_publisher(PoseStamped,'/harvest_hook/camera_pose',1)
        self.subs=[self.create_subscription(String,'/harvest_hook/key',lambda m:self.key(m.data),1),
            self.create_subscription(String,'/patrol/key',lambda m:self.external_stop() if m.data==' ' else None,1),
            self.create_subscription(String,'/patrol/state',self.handover,1)]
        self.handover_seen=None;self.boot_time=self.get_clock().now().nanoseconds/1e9
        self.detector=None
        if self.get_parameter('use_detector').value and self.source=='dataset':
            from .io import Detector
            self.detector=Detector(self.cfg['detector'],self.path)
        self.tf=tf2_ros.Buffer();self.listener=tf2_ros.TransformListener(self.tf,self)
        self.patrol=None
        mission=self.get_parameter('mission_config').value
        if mission:
            if self.source!='ros':raise ValueError('Patrol observation requires shared ROS camera input')
            from .patrol_session import PatrolObservation
            self.patrol=PatrolObservation(self,mission)
        if self.source=='dataset':
            dataset=Path(self.get_parameter('dataset').value)
            self.frames=sorted(p for p in dataset.glob('*.json') if p.stem.isdigit())
            if not self.frames:raise ValueError('dataset must contain numbered JSON + PNG + NPZ records; see README')
        elif self.source=='camera':
            from .io import CameraSource
            self.camera=CameraSource(self.cfg,self.path)
        else:
            for kind,topic,typ in [('rgb','rgb',Image),('depth','depth',Image),('info','camera_info',CameraInfo),('packet','detections',String)]:
                self.subs.append(self.create_subscription(typ,'/harvest_hook/input/'+topic,
                    lambda msg,k=kind:self.receive(k,msg),2))
        if self.window:
            cv2.namedWindow('Hook observation READ ONLY');cv2.setMouseCallback('Hook observation READ ONLY',self.mouse)
        self.timer=self.create_timer(.05,self.tick)
        self.get_logger().info('READ ONLY: click fruit, i=marker-only insertion preview, Space=stop, r=observe, q=quit. No motor interfaces.')

    def mouse(self,event,x,y,flags,param):
        if event==cv2.EVENT_LBUTTONDOWN:
            if self.patrol and (not self.patrol.active() or self.patrol.state['state'] not in ('HOLD','HOOK_FAILED')):
                return
            if self.patrol:
                group=self.patrol.state.get('target_group') or {}
                box=group.get('box')
                if not box or not box[0]<=x<=box[2] or not box[1]<=y<=box[3]:
                    self.get_logger().warning('Click must be inside the approached truss bounding box')
                    return
            self.pipeline.select(x,y)
            self.refresh_record()

    def external_stop(self):
        self.pipeline.paused=True
        self.invalidate('operator_stop')

    def refresh_record(self):
        # A manual selection after replay ends can re-evaluate that exact saved
        # exposure. This exception is confined to the read-only dataset UI.
        if self.source=='dataset' and self.last_frame is not None:
            self.pipeline.last_stamp=-float('inf')
            self.pipeline.stationary=self.cfg['stationary_frames']
            self.consume(self.last_frame)

    def key(self,key):
        if self.patrol and (key.lower() in ('s','h','c','b','r','q') or key==' '):
            self.patrol.key_pub.publish(String(data=' ' if key.lower()=='q' else key.lower()))
            if key.lower()=='q':self.context.try_shutdown()
            return
        if key==' ':
            self.pipeline.paused=True;self.pipeline.simulation=None
            self.invalidate('operator_stop')
        elif key.lower()=='r':self.pipeline.paused=False
        elif key.lower()=='i' and self.last_result is not None:
            if self.pipeline.preview_insertion(self.last_result):
                self.get_logger().info('20 mm marker preview only. No physical insertion request sent.')
        elif key.lower()=='q':self.pipeline.paused=True;self.context.try_shutdown()
        elif key.startswith('select:'):
            try:
                u,v=map(float,key.split(':')[1:]);self.pipeline.select(u,v);self.refresh_record()
            except ValueError:self.get_logger().warning('select:u:v required')

    def handover(self,msg):
        try:
            state=json.loads(msg.data)
            stamp=float(state.get('stamp',0))
            token=(state.get('session'),state.get('cycle'))
            if stamp<=self.boot_time or abs(self.get_clock().now().nanoseconds/1e9-stamp)>.5:return
            if state.get('state') in ('STOPPED','FAULT'):
                self.pipeline.paused=True
                self.invalidate('supervisor_'+state['state'].lower())
                return
            if token==self.handover_seen:return
            tracker=state.get('tracker') or {}
            if (state.get('state')=='HOLD' and str(state.get('reason','')).startswith('approach_complete;')
                    and tracker.get('stopped') is True and state.get('base_stopped') is True
                    and state.get('navigation_idle') is True):
                self.handover_seen=token
                self.get_logger().info('Fresh held approach received; observation only. Click one fruit in the held truss.')
                self.result_pub.publish(String(data=json.dumps(dict(session=self.pipeline.session,cycle=token,
                    state='OBSERVATION_READY',reason='approach_hold_received',motion_permitted=False))))
        except (ValueError,TypeError):return

    def receive(self,kind,msg):
        try:
            if kind=='packet':
                packet=json.loads(msg.data);key=(packet['sec'],packet['nanosec']);value=packet
            else:key=(msg.header.stamp.sec,msg.header.stamp.nanosec);value=msg
            entry=self.cache.setdefault(key,{});entry[kind]=value
            while len(self.cache)>4:self.cache.popitem(last=False)
            if not all(k in entry for k in ('rgb','depth','info','packet')):return
            rgb=self.bridge.imgmsg_to_cv2(entry['rgb'],'bgr8').copy()
            dep=self.bridge.imgmsg_to_cv2(entry['depth'],'32FC1').copy();dep[dep<=0]=np.nan
            info=entry['info'];packet=entry['packet']
            if any(entry[k].header.frame_id!=packet['frame_id'] for k in ('rgb','depth','info')):
                raise ValueError('RGB-D frame IDs disagree')
            from .cut_intrinsics import from_packet
            intr=from_packet(info,packet)
            detections=[]
            for det in packet['detections']:
                d=dict(det);mask=None
                if 'polygons' in d:
                    mask=np.zeros(dep.shape,np.uint8)
                    cv2.fillPoly(mask,[np.array(poly,np.int32) for poly in d.pop('polygons')],1)
                    mask=mask.astype(bool)
                d['mask']=mask;detections.append(d)
            self.pending_frame=Frame(rgb,dep,intr,np.eye(4),key[0]+key[1]*1e-9,detections,
                                     packet['frame_id'],simulated=bool(packet.get('synthetic',False)),
                                     metadata=dict(registered_pose=False, patrol=packet.get('patrol')))
            del self.cache[key]
        except (ValueError,KeyError,TypeError) as exc:self.get_logger().warning('Rejected frame bundle: '+str(exc))

    def register(self,frame):
        if self.source=='dataset':return frame
        if self.get_parameter('fixed_frame').value==self.get_parameter('camera_frame').value:
            self.pipeline.evidence.clear();frame.metadata['registered_pose']=False
            return frame  # An identity self-TF cannot register moving views.
        try:
            stamp=Time(seconds=int(frame.stamp),nanoseconds=int((frame.stamp-int(frame.stamp))*1e9))
            tf=self.tf.lookup_transform(self.get_parameter('fixed_frame').value,
                self.get_parameter('camera_frame').value,stamp)
            t=tf.transform.translation;q=tf.transform.rotation
            matrix=np.eye(4);matrix[:3,:3]=Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix();matrix[:3,3]=[t.x,t.y,t.z]
            frame.t_map_camera=matrix;frame.frame_id=self.get_parameter('fixed_frame').value
            frame.metadata['registered_pose']=True
            return frame

        except tf2_ros.TransformException:
            if not self.get_parameter('allow_camera_local').value:return None
            # No pose means no multi-view fusion/IK. A stationary local image
            # can still show hypotheses, explicitly unregistered.
            self.pipeline.evidence.clear();frame.metadata['registered_pose']=False
            return frame

    def load_record(self,path):
        frame=load_frame(path)
        if self.detector is not None:
            frame.detections,elapsed=self.detector.predict(frame.rgb)
            frame.metadata.update(model=self.detector.metadata,inference_sec=elapsed,model_inference=True)
        return frame

    def tick(self):
        if self.job is not None and self.job.done():
            try:
                frame=self.job.result()
                if frame is not None:self.consume(frame)
            except Exception as exc:
                self.get_logger().error('Observation failed; holding: '+str(exc))
                self.pub.publish(String(data=json.dumps(dict(status='NEED_REOBSERVATION',reason=str(exc),motion_permitted=False))))
                self.invalidate('camera_or_processing_error')
            self.job=None
        if self.job is None and not self.pipeline.paused:
            if self.source=='dataset' and self.index<len(self.frames):
                path=self.frames[self.index];self.index+=1;self.job=self.executor_pool.submit(self.load_record,path)
            elif self.source=='camera':self.job=self.executor_pool.submit(self.camera.capture)
            elif self.pending_frame is not None and (not self.patrol or self.patrol.can_process()):
                frame=self.pending_frame;self.pending_frame=None;self.consume(frame)
        if self.source!='dataset' and time.monotonic()-self.last_output_monotonic>self.cfg['max_age_sec']:
            self.invalidate('input_or_inference_timeout')
        if self.window and self.image is not None:cv2.imshow('Hook observation READ ONLY',self.image)
        if self.window:
            key=cv2.waitKey(1)&255
            if key!=255:self.key(chr(key))
        if self.pipeline.simulation and self.last_result:self.publish_markers(self.last_result)

    def invalidate(self,reason):
        self.pipeline.simulation=None
        self.pipeline.attachment_reference=None;self.pipeline.attachment_reference_stamp=None
        self.pipeline.attachment_pending=None;self.pipeline.attachment_pending_count=0
        if self.last_result is None or not self.last_result.get('candidates'):return
        self.last_result.update(status='NEED_REOBSERVATION',candidates=[],methods={},
            rejected_branches=[],view_plan=[],reason=[reason],observation_action='HOLD_INVALID_OBSERVATION')
        self.pub.publish(String(data=json.dumps(plain(self.last_result),allow_nan=False)))
        self.publish_markers(self.last_result)
        if self.last_frame is not None:
            self.image=self.pipeline.draw(self.last_frame,self.last_result)
        if self.image is not None:
            cv2.rectangle(self.image,(0,0),(self.image.shape[1],48),(0,0,80),-1)
            cv2.putText(self.image,'STALE / HELD: '+reason,(5,30),cv2.FONT_HERSHEY_SIMPLEX,.5,(255,255,255),1)
            overlay=self.bridge.cv2_to_imgmsg(self.image,'bgr8');overlay.header=self.header(self.last_result)
            self.overlay_pub.publish(overlay)

    def consume(self,frame):
        raw_frame=frame
        frame=self.register(frame)
        if frame is None:
            # TF arrives at the 10 Hz measured-control rate; wait for the next
            # endpoint to interpolate the exposure, never use latest-time TF.
            if self.patrol and self.get_clock().now().nanoseconds/1e9-raw_frame.stamp<self.cfg['max_age_sec']:
                self.pending_frame=raw_frame
            return
        self.last_frame=frame
        if self.patrol:self.pipeline.paused=False
        now=self.get_clock().now().nanoseconds/1e9
        result,self.image=self.pipeline.process(frame,now,self.source=='dataset')
        if self.patrol:
            self.patrol.observe(frame,result)
            self.patrol.draw(self.image)
        if not frame.metadata.get('registered_pose',self.source=='dataset'):
            result['view_plan']=[];result['reason'].append('camera_local_only_no_multiview_registration_or_IK')
        result['model']=frame.metadata.get('model')
        result['timing_sec']['inference']=frame.metadata.get('inference_sec')
        self.last_result=result
        self.last_output_monotonic=time.monotonic()
        if self.save_directory:
            save_frame(self.save_directory,self.saved,frame);self.saved+=1
        self.pub.publish(String(data=json.dumps(plain(result),allow_nan=False)))
        if result.get('observation_action'):
            self.view_pub.publish(String(data=json.dumps(plain(dict(session=self.pipeline.session,
                stamp=frame.stamp,action=result['observation_action'],
                proposal=result.get('next_view_recommendation'),motion_permitted=False)),allow_nan=False)))
        overlay=self.bridge.cv2_to_imgmsg(self.image,'bgr8');overlay.header=self.header(result)
        self.overlay_pub.publish(overlay)
        cloud=point_cloud2.create_cloud_xyz32(self.header(result),self.pipeline.evidence.cloud.astype(np.float32))
        self.cloud_pub.publish(cloud)
        pose=PoseStamped(header=self.header(result));p=frame.t_map_camera[:3,3];q=Rotation.from_matrix(frame.t_map_camera[:3,:3]).as_quat()
        pose.pose.position.x,pose.pose.position.y,pose.pose.position.z=map(float,p)
        pose.pose.orientation.x,pose.pose.orientation.y,pose.pose.orientation.z,pose.pose.orientation.w=map(float,q)
        self.pose_pub.publish(pose);self.publish_markers(result)

    def header(self,result):
        header=Header(frame_id=result['frame_id']);stamp=result['stamp']
        header.stamp.sec=int(stamp);header.stamp.nanosec=int((stamp-int(stamp))*1e9)
        return header

    def publish_markers(self,result):
        markers=[]
        delete=Marker(action=Marker.DELETEALL);markers.append(delete)
        def line(points,color,width=.0015,ns='hook'):
            m=Marker(header=self.header(result),ns=ns,id=len(markers),type=Marker.LINE_STRIP,action=Marker.ADD)
            m.pose.orientation.w=1.;m.scale.x=width
            m.color.r,m.color.g,m.color.b,m.color.a=color
            m.points=[Point(x=float(p[0]),y=float(p[1]),z=float(p[2])) for p in points];markers.append(m)
        h=self.cfg['hook']
        for branch in result.get('methods',{}).get('C',{}).get('candidates',[]):
            line(branch['points_m'],(0.,1.,.3,1.),.001,
                 'FUSED_OBSERVED_BRANCH_HYPOTHESIS' if branch.get('fused') else 'VISIBLE_BRANCH_HYPOTHESIS')
        for c in result.get('candidates',[])[:3]:
            contact=np.asarray(c['contact_m']);r=np.asarray(c['rotation_matrix'])
            start=np.asarray(c['start_pose']['position_m']);end=np.asarray(c['end_pose']['position_m'])
            line([start,end],(1.,.7,0.,1.),ns='push_20mm')
            line([end,end+np.asarray(c['pull_direction'])*.015],(.9,.1,.5,1.),ns='pull_DIRECTION_NOT_DISTANCE')
            for width,color,name in [(h['opening_width_m'],(0.,1.,1.,1.),'opening_20mm'),(h['outer_width_m'],(1.,.3,.1,1.),'outer_27mm')]:
                # Known planar outline only; dashed/labelled as depth unknown.
                shape=np.array([[-width/2,-.002,0],[width/2,-.002,0],[width/2,.002,0],[-width/2,.002,0],[-width/2,-.002,0]])
                line(shape@r.T+end,color,ns=name+'_NOT_FULL_SHAPE')
            line([contact-c['stem_axis']*.01,contact+c['stem_axis']*.01],(0.,1.,0.,1.),ns='stem_axis')
            # Photo-confirmed capture rectangle: 17mm between claws x 20mm
            # behind the front plane. It is an outline, not a closed-jaw model.
            w,d=h['capture_width_m'],h['capture_depth_m']
            outline=np.array([[-w/2,0,0],[w/2,0,0],[w/2,0,-d],[-w/2,0,-d],[-w/2,0,0]])
            line(outline@r.T+end,(.8,.2,1.,1.),ns='capture_17x20_outline')
            # Photo-inspired centre lines only, intentionally excluded from
            # collision geometry: pivot/base/stowed sweep remain unmeasured.
            radius=h['barb_tip_radius_m']
            for side in (-1,1):
                tip=h['opening_width_m']/2
                theta=np.linspace(0,np.pi/2,16)
                arc=np.column_stack((side*(tip+radius*np.cos(theta)),
                    np.zeros(len(theta)),-radius+radius*np.sin(theta)))
                wire=np.vstack(([side*(tip+radius),0,-h['capture_depth_m']],arc))
                line(wire@r.T+end,(.8,.8,.8,.8),.0006,'ILLUSTRATIVE_CURVED_CLAWS_NOT_CAD')
            m=Marker(header=self.header(result),ns='status',id=len(markers),type=Marker.TEXT_VIEW_FACING,action=Marker.ADD)
            m.pose.position=Point(x=float(contact[0]),y=float(contact[1]),z=float(contact[2]+.02));m.pose.orientation.w=1.
            m.scale.z=.008;m.color.r=1.;m.color.g=1.;m.color.a=1.
            gap=c['checks']['nominal_width_only']['minimum_clearance_m']
            m.text='PENDING: sampled gap '+('unknown' if gap is None else f'{gap*1000:.1f}mm')+'; no motion'
            markers.append(m)
        if self.pipeline.simulation:
            preview=self.pipeline.simulation;c=preview['candidate'];t=min(1.,(time.monotonic()-preview['start'])/2.)
            a=np.array(c['start_pose']['position_m']);b=np.array(c['end_pose']['position_m']);p=a+(b-a)*t
            line([p+np.array([0,0,-.003]),p+np.array([0,0,.003])],(1.,1.,1.,1.),.004,'MARKER_PREVIEW_ONLY')
        for view in result.get('view_plan',[]):
            p=np.asarray(view['pose']['position_m']);q=view['pose']['quaternion_xyzw'];r=Rotation.from_quat(q).as_matrix()
            line([p,p+r[:,2]*.025],(.2,.5,1.,.7),.001,'ideal_view_NOT_COMMAND')
        view=result.get('next_view_recommendation')
        if view:
            p=np.asarray(view['pose']['position_m']);q=view['pose']['quaternion_xyzw'];r=Rotation.from_quat(q).as_matrix()
            line([p,p+r[:,2]*.035],(1.,.2,1.,1.),.003,'NEXT_VIEW_PREDICTION_NOT_COMMAND')
        self.marker_pub.publish(MarkerArray(markers=markers))

    def close(self):
        self.pipeline.paused=True
        if self.job is not None:
            try:self.job.result(timeout=15.)
            except Exception:pass
        if self.camera:self.camera.close()
        self.executor_pool.shutdown(wait=False,cancel_futures=True)
        if self.window:cv2.destroyAllWindows()


def main(args=None):
    rclpy.init(args=args);node=None
    try:
        node=HookObserver();rclpy.spin(node)
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):pass
    finally:
        # Launch can forward SIGINT after the terminal already delivered it to
        # the process group. Do not interrupt HighGUI/device teardown halfway.
        signal.signal(signal.SIGINT,signal.SIG_IGN)
        if node:node.close();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
