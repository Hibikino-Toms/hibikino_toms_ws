"""Observation-only half of the patrol handshake; never commands hardware."""
import json
import time
from pathlib import Path
import cv2
import numpy as np
from std_msgs.msg import String
from .consensus import AimWindow
from .data import plain, save_frame


class PatrolObservation:
    def __init__(self, node, path):
        import yaml
        self.node = node
        with open(path, encoding='utf-8') as f:
            self.cfg = yaml.safe_load(f)['hook_observation']
        self.state = None
        self.received = 0.
        self.token = None
        self.window = None
        self.outcome = None
        self.record_dir = None
        self.frame_index = 0
        self.centre = self.front = None
        self.selected = None
        self.reference_fruit = None
        self.last_ready = -float('inf')
        self.last_cycle = None
        self.pub = node.create_publisher(String, '/patrol/hook_state', 1)
        self.key_pub = node.create_publisher(String, '/patrol/key', 1)
        node.subs.append(node.create_subscription(String, '/patrol/state', self.receive, 1))
        self.timer = node.create_timer(.1, self.tick)
        # Preserve identities through motion without relabelling another fruit.
        node.pipeline.cfg['tracking']['expiry_sec'] = 3*self.cfg['view_timeout_sec']+30
        node.pipeline.cfg['perception']['fragment_fusion_enabled']=self.cfg['multiview_fragment_fusion']
        node.pipeline.cfg['views']['active_selection_enabled']=False  # Supervisor owns 0/+20/-20.

    def receive(self, msg):
        try:
            state = json.loads(msg.data)
            if not -.05 <= self.node.get_clock().now().nanoseconds/1e9-state['stamp'] <= .5:
                return
            previous=None if self.state is None else self.state['state']
            self.state, self.received = state, time.monotonic()
            if state['state']!=previous and state['state'] in (
                    'HOOK_MOVING','RETURNING','STOPPED','FAULT','RECOVERING','RECOVERY_REQUIRED'):
                self.node.invalidate('patrol_'+state['state'].lower())
            cycle = (state['session'], state['cycle'])
            if cycle != self.last_cycle:
                self.last_cycle = cycle
                self.window = self.outcome = None
                self.centre = self.front = self.selected = None
                self.reference_fruit = None
                self.last_ready = -float('inf')
                self.token = None
                from .pipeline import Pipeline
                self.node.pipeline = Pipeline(self.node.pipeline.cfg)
            if state['state'] == 'HOOK_OBSERVING':
                token = (state['session'], state['cycle'], state['request'])
                if token != self.token:
                    self.token = token
                    self.window = self.outcome = None
                    self.record_dir = None
            elif state['state'] not in ('HOOK_CONFIRMED',):
                self.window = None
                if state['state'] not in ('HOOK_MOVING',):
                    self.outcome = None
        except (ValueError, KeyError, TypeError):
            return

    def active(self):
        return self.state is not None and time.monotonic()-self.received <= .6

    def can_process(self):
        # Do not fuse a moving/exploration camera or create neighbour identities
        # before the completed approach. The camera owner keeps recognizing.
        return self.active() and self.state['state'] in ('HOLD', 'HOOK_OBSERVING', 'HOOK_CONFIRMED', 'HOOK_FAILED')

    def observe(self, frame, result):
        if not self.active():
            return
        s = self.state
        tracker = s.get('tracker') or {}
        stopped = (tracker.get('stopped') and s.get('base_stopped') and s.get('navigation_idle')
                   and tracker.get('request') == s['request'] and tracker.get('mode') == 'HOLD')
        registered = frame.metadata.get('registered_pose', False)
        self.selected = result.get('selected_fruit_id')
        fruit = next((o for o in result.get('fruits', []) if o.get('id') == self.selected), None)
        if s['state']=='HOLD' and self.selected!=self.reference_fruit:
            self.centre=self.front=None
            self.reference_fruit=self.selected
        if fruit is not None and registered and stopped:
            self.last_ready=time.monotonic()
            if self.front is None:
                self.centre = np.asarray(fruit['point']).tolist()
                self.front = frame.t_map_camera.tolist()
        if s['state'] != 'HOOK_OBSERVING' or self.outcome is not None:
            return
        if not stopped:
            return
        if self.selected is None or self.front is None:
            return
        if self.window is None:
            # First exposure must be newer than the request/stop notification.
            if frame.stamp < s['hook_started_stamp']:
                return
            exposure_age=self.node.get_clock().now().nanoseconds/1e9-frame.stamp
            self.window = AimWindow(self.cfg, time.monotonic()-max(0.,exposure_age))
            self.record_dir = Path(self.cfg['record_directory']).expanduser()/(
                s['session'][:12]+f"_cycle{s['cycle']}_view{s['hook_view_index']}_request{s['request']}")
            self.record_dir.mkdir(parents=True, exist_ok=True)
        # Capturing lasts five seconds even when ten samples arrive earlier.
        if time.monotonic()-self.window.started <= self.cfg['capture_sec']:
            # Disk compression is outside the inference/state callbacks.
            previous=getattr(self,'save_job',None)
            if previous is not None and previous.done():previous.result()
            if previous is None or previous.done():
                self.save_job=self.node.executor_pool.submit(save_frame,self.record_dir/'frames',self.frame_index,frame)
            self.frame_index += 1
            if registered:
                self.window.add(result, time.monotonic())

    def tick(self):
        if not self.active():
            self.window = self.outcome = None
            return
        if self.window is not None and self.outcome is None and time.monotonic()-self.window.started >= self.cfg['capture_sec']:
            self.outcome = self.window.finish(time.monotonic())
            self.outcome['capture_elapsed_sec']=time.monotonic()-self.window.started
            self.outcome['sample_stamp_span_sec']=(0. if len(self.window.samples)<2 else
                self.window.samples[-1]['stamp']-self.window.samples[0]['stamp'])
            payload = dict(outcome=self.outcome, samples=self.window.samples,
                           control=self.state, config=self.cfg,effective_hook_config=self.node.cfg)
            (self.record_dir/'consensus.json').write_text(json.dumps(plain(payload), indent=2), encoding='utf-8')
            self.node.get_logger().info('Hook observation window: '+json.dumps(plain(
                {k:self.outcome.get(k) for k in ('accepted','count','inliers','reason','max_radius_m')})))
        s = self.state
        result = dict(stamp=self.node.get_clock().now().nanoseconds/1e9,
            observer_boot=self.node.pipeline.session, session=s['session'], cycle=s['cycle'],
            request=s['request'], phase=s['state'],
            selected_fruit_id=self.selected if time.monotonic()-self.last_ready<.65 else None,
            centre_m=self.centre, front_camera=self.front,
            capture_started=self.window is not None,
            count=0 if self.window is None else len(self.window.samples),
            outcome=self.outcome,
            elapsed_sec=0. if self.window is None else time.monotonic()-self.window.started)
        self.pub.publish(String(data=json.dumps(plain(result), allow_nan=False)))

    def draw(self, image):
        if not self.active():
            return
        s = self.state
        label = s['state']
        cv2.rectangle(image,(0,0),(image.shape[1],22),(20,20,20),-1)
        cv2.putText(image,'PATROL HOOK | click fruit | h=observe | c=return | Space=stop',
            (5,17),cv2.FONT_HERSHEY_SIMPLEX,.4,(255,255,255),1)
        color = (0, 210, 255)
        if label == 'HOLD':
            label = 'Click ONE fruit, then h = 5 second observation'
        elif label == 'HOOK_CONFIRMED':
            label = 'AIM CONFIRMED (observation only) | c = RETURNING'
            color = (0, 255, 0)
        elif label == 'HOOK_OBSERVING':
            count = 0 if self.window is None else len(self.window.samples)
            elapsed = 0 if self.window is None else min(self.cfg['capture_sec'], time.monotonic()-self.window.started)
            label = f"CAPTURE {s['hook_angle_deg']:+.0f}deg {elapsed:.1f}/{self.cfg['capture_sec']:.0f}s samples={count}"
            if self.window is None:
                label = 'Waiting for clicked fruit, registered RGB-D and measured stop'
        elif label == 'HOOK_FAILED':
            label = 'NO STABLE AIM | b = return without confirmation | Space = stop'
            color = (0, 100, 255)
        elif label == 'RECOVERING':
            label = 'HELD / RECOVERING: '+s['reason']
        elif label == 'RECOVERY_REQUIRED':
            label = 'HELD: operator check; r = clear; s = explicit restart'
        cv2.rectangle(image, (0, 49), (image.shape[1], 76), (20, 20, 20), -1)
        cv2.putText(image, label, (5, 68), cv2.FONT_HERSHEY_SIMPLEX, .44, color, 1)
        if s['state']=='HOOK_CONFIRMED' and s.get('hook_confirmed') and self.node.last_frame is not None:
            sample=s['hook_confirmed']['sample']
            frame=self.node.last_frame
            if sample['frame_id']==frame.frame_id:
                from vision_pkg.cutting.geometry import transform,project
                local=transform(np.linalg.inv(frame.t_map_camera),sample['candidate']['contact_m'])
                if local[2]>0:
                    uv=tuple(np.rint(project(local,frame.intr)).astype(int))
                    cv2.drawMarker(image,uv,(0,255,0),cv2.MARKER_CROSS,30,2)
                    cv2.putText(image,'CONFIRMED AIM',(uv[0]+12,uv[1]-14),
                        cv2.FONT_HERSHEY_SIMPLEX,.45,(0,255,0),1)
