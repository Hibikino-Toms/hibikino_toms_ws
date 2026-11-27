"""One-fruit observation session; explicit target lock, no automatic neighbour switch."""
import math
import time
import uuid
import cv2
import numpy as np
from .data import plain
from .mapping import FruitMap, Evidence
from .perception import fruit_observations, analyse
from .planning import candidates, view_plan, rank_views
from .fragments import BranchFusion


class Pipeline:
    def __init__(self,cfg):
        self.cfg=cfg; self.fruits=FruitMap(cfg['tracking']); self.evidence=Evidence(cfg)
        self.session=str(uuid.uuid4()); self.selected=None; self.click=None
        self.previous=None; self.stationary=0; self.last_stamp=-math.inf
        self.paused=False; self.simulation=None; self.revision=0
        self.front_forward=None
        self.fragments=BranchFusion(cfg)
        self.attachment_reference=None;self.attachment_pending=None;self.attachment_pending_count=0
        self.attachment_reference_stamp=None

    def select(self,u,v):
        self.click=(u,v)  # Explicit click can start a new fruit; no implicit switch.
        self.selected=None; self.evidence.branches.clear(); self.simulation=None
        self.fragments.clear()
        self.attachment_reference=None;self.attachment_pending=None;self.attachment_pending_count=0
        self.attachment_reference_stamp=None

    def filter_attachment(self,analysis,selected,stamp):
        """Hold a sudden anchor change; never keep displaying the old aim."""
        gate=self.cfg['perception'].get('attachment_jump_m',0.)
        branches=analysis['methods']['C']['candidates']
        if not branches:
            self.attachment_pending=None;self.attachment_pending_count=0
            return
        if not gate:return
        anchor=np.asarray(branches[0]['root_m'])-selected['surface_point']
        if self.attachment_reference is None or np.linalg.norm(anchor-self.attachment_reference)<=gate:
            alpha=self.cfg['perception'].get('attachment_reference_alpha',.35)
            self.attachment_reference=(anchor.copy() if self.attachment_reference is None
                                       else (1-alpha)*self.attachment_reference+alpha*anchor)
            self.attachment_reference_stamp=stamp;self.attachment_pending=None
            self.attachment_pending_count=0;return
        if self.attachment_pending is not None and np.linalg.norm(anchor-self.attachment_pending)<=gate/2:
            self.attachment_pending_count+=1
        else:self.attachment_pending=anchor.copy();self.attachment_pending_count=1
        if self.attachment_pending_count>=self.cfg['perception'].get('attachment_reacquire_frames',3):
            self.attachment_reference=anchor.copy();self.attachment_pending=None
            self.attachment_reference_stamp=stamp
            self.attachment_pending_count=0;return
        for method in ('B','C'):
            analysis['rejected'].extend(dict(b,reason='attachment_estimate_jump')
                                        for b in analysis['methods'][method]['candidates'])
            analysis['methods'][method].update(candidates=[],status='NEED_REOBSERVATION',
                                               reason='attachment_estimate_jump')

    def process(self,frame,now=None,replay=False):
        started=time.perf_counter(); frame.validate()
        result=dict(session=self.session,stamp=frame.stamp,frame_id=frame.frame_id,units='m,rad,s',
            simulated=frame.simulated,observation_age_sec=None if now is None else now-frame.stamp,
            motion_permitted=False,mode='READ_ONLY',selected_fruit_id=self.selected,
            candidates=[],methods={},view_plan=[],timing_sec={},status='NEED_REOBSERVATION',reason=[])
        def finish(reason=None):
            if reason: result['reason'].append(reason)
            if reason in ('operator_stop','stale_or_future_image','capture_TF_time_mismatch',
                          'waiting_for_camera_stop','locked_fruit_lost_or_ambiguous_no_neighbour_switch'):
                self.attachment_reference=None;self.attachment_reference_stamp=None
                self.attachment_pending=None;self.attachment_pending_count=0
            if not result['candidates']:self.simulation=None
            if not replay and now is not None and now-frame.stamp+time.perf_counter()-started>self.cfg['max_age_sec']:
                result.update(status='NEED_REOBSERVATION',candidates=[],methods={},view_plan=[])
                result['reason'].append('observation_expired_during_processing')
                self.simulation=None
                self.evidence.clear()
                self.fragments.clear()
                self.attachment_reference=None;self.attachment_reference_stamp=None
                self.attachment_pending=None;self.attachment_pending_count=0
                result.update(fused_views=0,occupied_points=0)
            result['timing_sec']['total']=time.perf_counter()-started
            return result,self.draw(frame,result)
        if self.paused: return finish('operator_stop')
        if frame.stamp <= self.last_stamp: return finish('duplicate_or_out_of_order_frame')
        if not replay and (now is None or not -.02 <= now-frame.stamp <= self.cfg['max_age_sec']):
            return finish('stale_or_future_image')
        if abs(frame.pose_gap_sec)>self.cfg['max_pose_gap_sec']: return finish('capture_TF_time_mismatch')
        self.last_stamp=frame.stamp
        registered = frame.metadata.get('registered_pose', True)
        if not registered:
            self.evidence.clear()
            self.fragments.clear()
            result['reason'].append('camera_local_only_no_multiview_registration_or_IK')
        if self.previous is not None:
            translation=np.linalg.norm(frame.t_map_camera[:3,3]-self.previous[:3,3])
            angle=math.acos(np.clip((np.trace(self.previous[:3,:3].T@frame.t_map_camera[:3,:3])-1)/2,-1,1))
            stable=(translation <= self.cfg['stationary_translation_m'] and
                    angle <= math.radians(self.cfg['stationary_rotation_deg']))
            self.stationary=self.stationary+1 if stable else 0
        self.previous=frame.t_map_camera.copy()
        if self.stationary<self.cfg['stationary_frames']: return finish('waiting_for_camera_stop')
        if registered and self.front_forward is None:self.front_forward=frame.t_map_camera[:3,2].copy()
        before=time.perf_counter()
        observations=self.fruits.update(fruit_observations(frame,self.cfg),frame.stamp)
        result['fruits']=observations
        result['timing_sec']['fruit_mapping']=time.perf_counter()-before
        if self.fruits.revision != self.revision:
            self.evidence.clear(); self.revision=self.fruits.revision
            self.fragments.clear()
            self.attachment_reference=None;self.attachment_pending=None;self.attachment_pending_count=0
            self.attachment_reference_stamp=None
            result['reason'].append('scene_changed_old_cloud_and_branch_evidence_discarded')
        if self.click is not None:
            u,v=self.click; self.click=None
            if 0<=u<frame.rgb.shape[1] and 0<=v<frame.rgb.shape[0]:
                hits=[o for o in observations if o.get('id') and frame.detections[o['index']].get('mask') is not None
                      and frame.detections[o['index']]['mask'][int(v),int(u)]]
                if len(hits)==1: self.selected=hits[0]['id']
                else: return finish('click_does_not_identify_one_depth_supported_fruit')
        result['selected_fruit_id']=self.selected
        points=[o['point'] for o in observations if o.get('point') is not None]
        if points:
            centre=np.mean(points,axis=0)
            result['truss_centre_tentative_m']=centre
            result['truss_centre_kind']='mean_of_visible_tentative_fruit_centres_not_full_3D_truss_centre'
            result['front_surface_distance_m']=min(o['front_distance_m'] for o in observations if o.get('point') is not None)
            result['view_plan']=view_plan(centre,frame,self.cfg,self.front_forward) if registered else []
        before=time.perf_counter(); self.evidence.add(frame)
        result['timing_sec']['pointcloud']=time.perf_counter()-before
        result['fused_views']=len(self.evidence.frames); result['occupied_points']=len(self.evidence.cloud)
        if self.selected is None: return finish('click_one_fruit_to_lock')
        selected=next((o for o in observations if o.get('id')==self.selected),None)
        if selected is None:
            self.simulation=None
            return finish('locked_fruit_lost_or_ambiguous_no_neighbour_switch')
        if selected['centre_kind'] != 'sphere_fit_tentative':
            result['reason'].append('fruit_centre_not_reconstructed_only_visible_surface')
        hint=None
        if (self.attachment_reference_stamp is not None and frame.stamp-self.attachment_reference_stamp>
            self.cfg['perception'].get('attachment_hint_max_age_sec',1.)):
            self.attachment_reference=None;self.attachment_reference_stamp=None
            self.attachment_pending=None;self.attachment_pending_count=0
        if (self.attachment_reference_stamp is not None and
            0<frame.stamp-self.attachment_reference_stamp<=self.cfg['perception'].get('attachment_hint_max_age_sec',1.)):
            hint=selected['surface_point']+self.attachment_reference
        analysis=analyse(frame,selected,self.cfg,root_hint=hint)
        result['branch_support']=analysis.get('support_diagnostics',{})
        if self.cfg['perception'].get('fragment_fusion_enabled',False) and registered:
            before=time.perf_counter()
            fused,diagnostic=self.fragments.add(frame,selected,self.selected)
            result['fragment_fusion']=diagnostic
            result['timing_sec']['fragment_fusion']=time.perf_counter()-before
            if diagnostic['reason']=='ambiguous_multiview_calyx_connections':
                for method in ('B','C'):
                    analysis['methods'][method].update(candidates=[],status='NEED_REOBSERVATION',
                        reason=diagnostic['reason'])
            if fused:
                for method in ('B','C'):
                    current=analysis['methods'][method]['candidates']
                    conflict=any(np.linalg.norm(b['contact_m']-fused[0]['contact_m'])>
                        self.cfg['perception']['correspondence_gate_m'] or
                        np.linalg.norm(b['root_m']-fused[0]['root_m'])>
                        self.cfg['perception']['correspondence_gate_m'] or
                        abs(b['axis']@fused[0]['axis'])<math.cos(math.radians(
                            self.cfg['perception']['branch_axis_agreement_deg'])) for b in current)
                    if conflict:
                        analysis['methods'][method].update(candidates=[],status='NEED_REOBSERVATION',
                            reason='current_and_multiview_branch_disagree')
                    elif not current:
                        analysis['methods'][method].update(candidates=[dict(b,score=.5+
                            (.2*b['peduncle_support'] if method=='C' else 0.)) for b in fused],
                            status='CANDIDATE',reason='observed_edge_multiview_branch_hypothesis')
        elif self.cfg['perception'].get('fragment_fusion_enabled',False):
            result['fragment_fusion']=dict(views=1,reason='camera_pose_unregistered_single_frame_only')
        self.filter_attachment(analysis,selected,frame.stamp)
        result['methods']=analysis['methods']; result['rejected_branches']=analysis['rejected']
        result['timing_sec']['branch_perception']=analysis['processing_sec']
        for branch in analysis['methods']['C']['candidates']:
            branch['fruit_id']=self.selected
            supports=branch['independent_views'] if branch.get('fused') else self.evidence.supports(self.selected,branch,frame)
            before=time.perf_counter()
            result['candidates'].extend(candidates(branch,frame,self.cfg,self.evidence,supports))
            result['timing_sec']['planning']=time.perf_counter()-before
        if result['candidates']:
            result['status']='GEOMETRY_OR_CALIBRATION_PENDING'
            result['reason'].append('insertion_hypotheses_generated_not_motion_approval')
        else: result['reason'].append(analysis['methods']['C']['reason'])
        enough=any(c['independent_views']>=self.cfg['perception']['min_independent_views']
                   and c['opening_fits'] for c in result['candidates'])
        result['observation_action']=('STOP_OBSERVING_REVIEW_CANDIDATE' if enough and self.cfg['views']['early_stop']
                                      else 'REQUEST_ANOTHER_VIEW')
        side=analysis['methods']['A']['next_side']
        desired=-20 if side=='left' else 20
        # Read-only recommendation. Never imply that unavailable pitch or an
        # uncalibrated mount can execute these ideal centre-pointing poses.
        choices=[]
        for proposal in result['view_plan']:
            p=np.asarray(proposal['pose']['position_m'])
            visited=any(np.linalg.norm(f.t_map_camera[:3,3]-p)<.025 for f in self.evidence.frames)
            proposal['observed_near_ideal_position']=visited
            if not visited:choices.append(proposal)
        order={0:0,desired:1,-desired:2,2*desired:3,-2*desired:4}
        choices.sort(key=lambda v:(order[v['azimuth_deg']],abs(v['height_above_centre_m']-.08)))
        before=time.perf_counter()
        if choices and self.cfg['views'].get('active_selection_enabled',False):
            interest=[]
            for rec in self.fragments.records:
                for frag in rec['fragments']:
                    interest.extend(frag['points_m'][frag['root_flags']])
                    interest.extend(frag['points_m'][[0,-1]])
            if len(interest):choices=rank_views(choices,interest,self.evidence,self.cfg,side)
        result['timing_sec']['view_selection']=time.perf_counter()-before
        exhausted=registered and (not choices or len(self.evidence.frames)>=self.cfg['max_views'])
        if exhausted and not enough:
            result['observation_action']='HOLD_REOBSERVATION_LIMIT_OR_COVERAGE_REACHED'
            result['reason'].append('no_unvisited_view_within_configured_budget')
        if not registered:
            result['observation_action']='REVIEW_SINGLE_VIEW_AIM' if result['candidates'] else 'NEED_BETTER_SINGLE_VIEW'
            result['reason'].append('multiview_requires_capture_pose_registration')
        if choices and not enough and not exhausted:result['next_view_recommendation']=dict(choices[0],
            reason=('unresolved_branch_predicted_visibility' if 'view_score' in choices[0]
                    else 'less_occluded_side_from_visible_neighbour_fruits'),motion_permitted=False)
        result['detail_observation_distance_range_m']=self.cfg['views']['detail_distance_range_m']
        return finish()

    def preview_insertion(self,result):
        # Keyboard preview animates markers only, including for physical camera
        # records. There is deliberately no publisher/API to a motor controller.
        if self.paused or not result.get('candidates'): return False
        self.simulation=dict(start=time.monotonic(),candidate=result['candidates'][0])
        return True

    def draw(self,frame,result):
        image=frame.rgb.copy()
        for o in result.get('fruits',[]):
            d=frame.detections[o['index']]; color=(0,255,255) if o.get('id')==self.selected else (255,180,0)
            cv2.rectangle(image,tuple(map(int,d['box'][:2])),tuple(map(int,d['box'][2:])),color,1)
            cv2.putText(image,f"fruit {o.get('id','?')} {d.get('center_source','mask')}",
                        (int(d['box'][0]),min(image.shape[0]-6,int(d['box'][3])+15)),
                        cv2.FONT_HERSHEY_SIMPLEX,.45,color,1)
        for p in result.get('rejected_branches',[]):
            uv=np.asarray(p.get('pixels',[]),np.int32)
            if len(uv):
                cv2.polylines(image,[uv],False,(0,0,255),2)
                cv2.putText(image,p['reason'][:35],tuple(uv[-1]),cv2.FONT_HERSHEY_SIMPLEX,.35,(0,0,255),1)
        for p in result.get('methods',{}).get('C',{}).get('candidates',[]):
            uv=np.asarray(p['pixels'],np.int32); cv2.polylines(image,[uv],False,(0,255,0),2)
            uv=tuple(map(int,p['calyx_pixel'])); cv2.circle(image,uv,5,(255,0,255),2)
            cv2.putText(image,'attachment estimate',(uv[0]+10,max(55,uv[1]-10)),cv2.FONT_HERSHEY_SIMPLEX,.4,(255,0,255),1)
            if p.get('fused'):
                cv2.putText(image,'MULTIVIEW projection / local tangent',
                    (5,image.shape[0]-46),cv2.FONT_HERSHEY_SIMPLEX,.45,(0,255,0),1)
        from vision_pkg.cutting.geometry import transform, project
        inverse=np.linalg.inv(frame.t_map_camera)
        for candidate in result.get('candidates',[])[:1]:
            start=transform(inverse,candidate['start_pose']['position_m'])
            end=transform(inverse,candidate['end_pose']['position_m'])
            if min(start[2],end[2]) <= 0:continue
            a,b=(tuple(np.rint(project(p,frame.intr)).astype(int)) for p in (start,end))
            cv2.arrowedLine(image,a,b,(0,210,255),2,tipLength=.2)
            cv2.circle(image,b,5,(255,255,0),2)
            for dx,dy in ((1,0),(-1,0),(0,1),(0,-1)):
                cv2.line(image,(b[0]+dx*8,b[1]+dy*8),(b[0]+dx*17,b[1]+dy*17),(255,255,0),2)
            cv2.putText(image,'HOOK AIM / unverified',(b[0]+12,b[1]+18),
                        cv2.FONT_HERSHEY_SIMPLEX,.4,(255,255,0),1)
            width=np.asarray(candidate['opening_width_axis'])*candidate['opening_width_m']/2
            points=transform(inverse,np.array([candidate['contact_m']-width,candidate['contact_m']+width]))
            if np.all(points[:,2]>0):
                endpoints=[tuple(np.rint(project(p,frame.intr)).astype(int)) for p in points]
                cv2.line(image,*endpoints,(255,255,0),2)
            camera_direction=frame.t_map_camera[:3,:3].T@candidate['insertion_direction']
            direction_text=','.join(f'{v:+.2f}' for v in camera_direction)
            cv2.putText(image,'20mm push HYPOTHESIS / cyan aperture 20mm',
                        (5,image.shape[0]-28),cv2.FONT_HERSHEY_SIMPLEX,.45,(0,210,255),1)
            cv2.putText(image,'Push optical [right,down,forward]=['+direction_text+']',
                        (5,image.shape[0]-10),cv2.FONT_HERSHEY_SIMPLEX,.4,(0,210,255),1)
        cv2.rectangle(image,(0,0),(image.shape[1],48),(20,20,20),-1)
        cv2.putText(image,'READ ONLY | click fruit | i=20mm marker preview | Space=stop | r=observe',
                    (5,17),cv2.FONT_HERSHEY_SIMPLEX,.4,(255,255,255),1)
        cv2.putText(image,result['status']+' '+','.join(result['reason'])[:80],(5,37),cv2.FONT_HERSHEY_SIMPLEX,.4,(0,200,255),1)
        return image
