"""Camera-confirmed goals on the original case's continuous event clock.

Only the supplied goal positions change. Original constructor scheduling nodes,
plan/build_preview/step, inverse dynamics and apply execute unchanged.
"""
import ast
from pathlib import Path
from types import SimpleNamespace
from dataclasses import asdict
import numpy as np
from .wbc_source_reference import SourceStairGait,source_components
from .terrain_task import source_footprint
from .terrain_geometry import observe_terrain_bands,observed_plane_interval
from .landing_offset import observe_landing_residual,observe_lateral_landing_residual,same_foot_lane_bias
from .descent_entry import entrance_indices,repeat_position,observed_return_plane
from .lateral_terrain import observe_lateral_section


def original_event_schedule(goals,config):
    cls,_,_=source_components()
    tree=ast.parse(Path(cls.plan.__code__.co_filename).read_text())
    constructor=next(n for c in tree.body if isinstance(c,ast.ClassDef) and c.name=='AlternatingStairs'
        for n in c.body if isinstance(n,ast.FunctionDef) and n.name=='__init__')
    selected=[]
    for node in constructor.body:
        if isinstance(node,ast.Assign):
            names=[t.id if isinstance(t,ast.Name) else t.attr if isinstance(t,ast.Attribute) else '' for t in node.targets]
            if any(n in ['t','period','swing','previous_z','descent_start_time','end_time'] for n in names):selected.append(node)
        elif isinstance(node,ast.For) and isinstance(node.target,ast.Tuple) and [n.id for n in node.target.elts]==['i','x']:
            selected.append(node)
    # Numeric samples derived solely from already validated camera-map goals.
    # No scene or arbitrary world-query interface is exposed to the executor.
    values={(float(p[0]),float(config['half_width_m']*(1 if i%2==0 else -1))):float(p[2])+.004 for i,p in enumerate(goals)}
    def sample(x,y):return values[(float(x),float(y))],None
    output=SimpleNamespace(events=[])
    context={'self':output,'c':config,'np':np,'robot':SimpleNamespace(surface=SimpleNamespace(sample=sample)),
        'targets':[float(p[0]) for p in goals]}
    exec(compile(ast.Module(body=selected,type_ignores=[]),cls.plan.__code__.co_filename,'exec'),context)
    return output


def original_collect_positions(goals,config):
    cls,_,_=source_components();tree=ast.parse(Path(cls.plan.__code__.co_filename).read_text())
    constructor=next(n for c in tree.body if isinstance(c,ast.ClassDef) and c.name=='AlternatingStairs'
        for n in c.body if isinstance(n,ast.FunctionDef) and n.name=='__init__')
    nodes=[n for n in constructor.body if (isinstance(n,ast.Assign) and any(isinstance(t,ast.Name) and t.id=='last' for t in n.targets))
        or (isinstance(n,ast.AugAssign) and isinstance(n.target,ast.Name) and n.target.id=='targets')]
    context={'targets':[float(p[0]) for p in goals],'c':config}
    exec(compile(ast.Module(body=nodes,type_ignores=[]),cls.plan.__code__.co_filename,'exec'),context)
    return context['targets'][len(goals):]


class OriginalCaseStairSequence:
    def __init__(self,dt,names,executor,landing_forward_offset_m=0.,dynamic_landing_compensation=False,landing_offset_priors_m=None,landing_context_offsets_m=None,lateral_terrain_alignment=False,lateral_reference_offsets_by_side_m=None,geometric_support_preview=False,same_foot_alignment=False,touchdown_height_bias_m=0.,lane_transfer=None,entry_only=False,second_trim_m=None):
        self.dt=dt;self.names=list(names);self.executor=executor;self.gait=None
        self.entry_only=bool(entry_only)
        self.descent_refinements={}
        self.observed_exit_plane=False
        self.exit_plane_forward_offset_m=0.
        self.refresh_return_ground_geometry=False
        self.fresh_descent_geometry=False
        self.fresh_descent_geometry_ordinals=set()
        self.fresh_descent_geometry_gains_by_ordinal={}
        self.height_only_ordinals=set()
        self.lateral_alignment_ordinals=set()
        self.descent_refinement_release_s={}
        if self.entry_only and (same_foot_alignment or lane_transfer or geometric_support_preview or touchdown_height_bias_m):
            raise ValueError('Entry-only mode does not accept later corrections or altered preview inputs')
        self.second_trim_m=None
        if second_trim_m is not None:
            trim=np.asarray(second_trim_m,float)
            if not self.entry_only or trim.shape!=(2,) or not np.isfinite(trim).all() or (abs(trim)>.04).any():
                raise ValueError('Expected a bounded XY refinement for the second descending tread')
            self.second_trim_m=trim.copy()
        self.started=False;self.goals=[];self.decisions=[];self.loaded_events=set()
        self.completed_steps=0;self.last_plan=-1.;self.confirmed_at=None;self.phase='WAIT_VISUAL_FIRST_STAIR'
        self.preview_initial_state=None
        self.floor_tail_queued=False
        self.fixed_v90=None
        self.refined_events=set();self.position_updates=[]
        self.depth_edges=();self.require_depth_edges=False
        self.lateral_depth_edges=();self.lateral_terrain_alignment=bool(lateral_terrain_alignment)
        self.touchdown_height_bias_m=float(touchdown_height_bias_m)
        if not -.035<=self.touchdown_height_bias_m<=0.:
            raise ValueError('Unsupported measured touchdown height correction')
        self.same_foot_alignment=bool(same_foot_alignment)
        if self.same_foot_alignment and not (dynamic_landing_compensation and lateral_terrain_alignment):
            raise ValueError('Same-foot alignment requires dynamic lateral terrain observations')
        self.touchdown_lanes={}
        self.lane_transfer=None
        if lane_transfer is not None:
            side=lane_transfer['side'];delta=float(lane_transfer['offset_m'])
            if not self.same_foot_alignment or side not in (0,1) or not np.isfinite(delta) or abs(delta)>.085:
                raise ValueError('Invalid same-foot terrain transition calibration')
            self.lane_transfer=(side,delta)
        self.geometric_support_preview=bool(geometric_support_preview)
        self.landing_lateral_offsets_m=np.zeros(2) if lateral_reference_offsets_by_side_m is None else np.asarray(lateral_reference_offsets_by_side_m,float).copy()
        if self.landing_lateral_offsets_m.shape!=(2,) or not np.isfinite(self.landing_lateral_offsets_m).all() or (abs(self.landing_lateral_offsets_m)>.15).any():
            raise ValueError('Lateral landing reference calibration range')
        self.lateral_offset_revisions=np.zeros(2,np.int64);self.lateral_residual_samples={}
        self.dynamic_landing_compensation=bool(dynamic_landing_compensation)
        self.offset_revision=0;self.refined_offset_revision={};self.landing_residual_samples={}
        self.landing_forward_offset_m=float(landing_forward_offset_m)
        if not np.isfinite(self.landing_forward_offset_m) or abs(self.landing_forward_offset_m)>.15:
            raise ValueError('Source landing position calibration range')
        self.landing_offsets_by_side=np.full(2,self.landing_forward_offset_m)
        self.offset_revisions_by_side=np.zeros(2,np.int64)
        self.landing_offset_priors_m=None
        self.landing_common_offset_m=0.
        if landing_offset_priors_m is not None:
            priors=np.asarray(landing_offset_priors_m,float)
            if priors.shape!=(2,) or not np.isfinite(priors).all() or (abs(priors)>.15).any():
                raise ValueError('Per-foot landing calibration range')
            self.landing_offset_priors_m=priors.copy()
            self.landing_offsets_by_side=priors.copy()
        self.landing_context_offsets_m={};self.landing_context_revisions={};self.landing_context_measurements={}
        if landing_context_offsets_m is not None:
            if set(landing_context_offsets_m)!={'CREST_DESCENT','CONTINUED_DESCENT'}:
                raise ValueError('Landing terrain transition calibration keys')
            if not all(np.isfinite(v) and abs(v)<=.15 for v in landing_context_offsets_m.values()):
                raise ValueError('Landing terrain transition calibration range')
            self.landing_context_offsets_m=dict(landing_context_offsets_m)
            self.landing_context_revisions={key:0 for key in landing_context_offsets_m}

    def _landing_bias(self,side,evidence):
        if self.landing_context_offsets_m and evidence and evidence.get('source_descending_transition'):
            context='CONTINUED_DESCENT' if evidence.get('prior_transition_descending',False) else 'CREST_DESCENT'
            return context,self.landing_context_offsets_m[context],self.landing_context_revisions[context]
        value=float(self.landing_offsets_by_side[side]) if self.dynamic_landing_compensation else self.landing_forward_offset_m
        revision=int(self.offset_revisions_by_side[side]) if self.dynamic_landing_compensation else self.offset_revision
        return None,value,revision

    def _descent_ordinal(self,index):
        pair=entrance_indices(self.decisions)
        return index-pair[0]+1 if pair is not None and index>=pair[0] else None

    def _fresh_geometry_active(self,ordinal):
        return self.fresh_descent_geometry or ordinal in self.fresh_descent_geometry_ordinals

    def _lateral_alignment_active(self,index):
        if not self.lateral_terrain_alignment:return False
        if not self.lateral_alignment_ordinals:return True
        return index is not None and self._descent_ordinal(index) in self.lateral_alignment_ordinals

    def observe_landing_geometry(self,sample,now):
        if self.entry_only:return None
        if not self.dynamic_landing_compensation or not self.started or not 0<=now-sample['timestamp']<.5:return None
        gait=self.gait;clock=sample['timestamp']-gait.epoch-gait.engine.clock_delay
        _,active=gait.engine.plan(clock)
        if active:return None
        for index,(_,end,side,_) in enumerate(gait.engine.events):
            if not end+.05<=clock<=end+.2:continue
            # The original toe push-off can unload the rear foot during its
            # commanded double support. The landed foot alone supplies this
            # geometric measurement; do not add a two-contact control gate.
            if not sample['contacts'][side]:continue
            decision=self.decisions[index];band=decision.get('observed_tread') or {}
            if not band.get('source_descending_transition'):continue
            width=band['back_case_x_m']-band['front_case_x_m']
            observation=observe_landing_residual(self.depth_edges,gait.frame,gait.origin,sample['feet'][side],
                sample['up'][side],sample['loads'][side],width,sample['timestamp'])
            if observation is None:return None
            samples=self.landing_residual_samples.setdefault(index,{})
            if observation.timestamp_s in samples:return None
            applied=decision.get('landing_position_compensation',{}).get('applied_forward_m',0.)
            samples[observation.timestamp_s]=applied+observation.centre_minus_foot_m
            reference_bound=min(.15,.5*width)
            required=float(np.median(list(samples.values())))
            proposed=float(np.clip(required,-reference_bound,reference_bound))
            context,previous,_=self._landing_bias(side,band)
            bilateral_ready=True
            if context=='CONTINUED_DESCENT':
                measurements=self.landing_context_measurements.setdefault(context,{})
                measurements[side]=(index,required)
                bilateral_ready=set(measurements)=={0,1} and abs(measurements[0][0]-measurements[1][0])==1
                # A shared continued-descent bias requires both feet on
                # adjacent completed landings. One foot cannot overwrite the
                # other foot's calibration. Equal weight per event, not frame.
                proposed=float(np.clip(np.median([m[1] for m in measurements.values()]),-reference_bound,reference_bound)) if bilateral_ready else previous
            proposed_by_side=self.landing_offsets_by_side.copy();proposed_by_side[side]=proposed
            common=self.landing_common_offset_m
            if self.landing_offset_priors_m is not None and context is None:
                # Keep the measured left/right calibration difference. The
                # newest landing supplies a common translation correction,
                # also available to the next (opposite-foot) unstarted goal.
                # This is a zero-order estimate, with no future pose forecast.
                common=required-float(self.landing_offset_priors_m[side])
                proposed_by_side=np.clip(self.landing_offset_priors_m+common,-reference_bound,reference_bound)
            changed_sides=abs(proposed_by_side-self.landing_offsets_by_side)>max(.001,.5*observation.edge_bracket_m)
            changed=abs(proposed-previous)>max(.001,.5*observation.edge_bracket_m) if context else bool(changed_sides.any())
            if changed and context:
                self.landing_context_offsets_m[context]=proposed
                self.landing_context_revisions[context]+=1;self.offset_revision+=1
                self.landing_forward_offset_m=proposed
            elif changed:
                self.landing_offsets_by_side[changed_sides]=proposed_by_side[changed_sides]
                self.landing_forward_offset_m=float(self.landing_offsets_by_side[side])
                self.landing_common_offset_m=common
                self.offset_revision+=1;self.offset_revisions_by_side[changed_sides]+=1
            lateral=None;lateral_changed=False
            if self._lateral_alignment_active(index):
                lateral=observe_lateral_landing_residual(self.lateral_depth_edges,gait.frame,gait.origin,sample['feet'][side],
                    sample['up'][side],sample['loads'][side],gait.cfg['half_width_m'],side,sample['timestamp'])
                if lateral is not None:
                    applied_y=decision.get('landing_position_compensation',{}).get('lateral_reference_bias_m',0.)
                    if self.same_foot_alignment:
                        # The actual frozen source command already includes its applied bias.
                        # Never add that bias again when predicting the next same-side landing.
                        command_y=float(gait.engine.events[index][3][1])
                        self.touchdown_lanes.setdefault((index,side),{})[lateral.timestamp_s]=(
                            lateral.measured_midline_case_y_m,command_y-lateral.foot_case_y_m)
                    ys=self.lateral_residual_samples.setdefault(index,{})
                    ys[lateral.timestamp_s]=applied_y+lateral.desired_minus_foot_m
                    proposed_y=float(np.clip(np.median(list(ys.values())),-gait.cfg['half_width_m'],gait.cfg['half_width_m']))
                    lateral_changed=bool(abs(proposed_y-self.landing_lateral_offsets_m[side])>max(.001,lateral.uncertainty_m))
                    if lateral_changed:
                        self.landing_lateral_offsets_m[side]=proposed_y;self.lateral_offset_revisions[side]+=1
            return {'timestamp':float(now),'observation_timestamp_s':sample['timestamp'],'source_event_index':index,
                'component':'visual_dynamic_landing_bias','side':side,'measurement':asdict(observation),'samples':len(samples),
                'previous_forward_offset_m':previous,'proposed_forward_offset_m':proposed,
                'forward_offset_m':self._landing_bias(side,band)[1],'offset_updated':changed,'revision':self.offset_revision,
                'forward_offsets_by_side_m':self.landing_offsets_by_side.tolist(),
                'reference_offset_bound_m':reference_bound,
                'offset_estimation':'MEASURED_TERRAIN_TRANSITION' if context else 'CALIBRATED_PER_FOOT_PLUS_LATEST_COMMON_TRANSLATION' if self.landing_offset_priors_m is not None else 'INDEPENDENT_PER_FOOT',
                'offset_context':context,'terrain_transition_offsets_m':dict(self.landing_context_offsets_m),
                'measured_required_forward_offset_m':required,'bilateral_context_ready':bilateral_ready,
                'common_translation_offset_m':self.landing_common_offset_m,
                'calibrated_priors_by_side_m':None if self.landing_offset_priors_m is None else self.landing_offset_priors_m.tolist(),
                'lateral_measurement':None if lateral is None else asdict(lateral),
                'lateral_offset_updated':lateral_changed,'lateral_reference_offsets_by_side_m':self.landing_lateral_offsets_m.tolist(),
                'lateral_offset_revision':int(self.lateral_offset_revisions[side]),
                'vision_role':'MEASURED_GEOMETRIC_LANDING_RESIDUAL','original_action_clock_changed':False}
        return None

    def _bands(self,terrain,lane,now):
        args=(terrain,self.gait.frame,self.gait.origin,lane,now)
        if self.require_depth_edges:
            return observe_terrain_bands(*args,depth_edges=self.depth_edges,require_depth_edges=True)
        return observe_terrain_bands(*args)

    def shift_odom(self,R,t):
        if self.gait is not None:self.gait.shift_odom(R,t)

    def _transfer_bias(self,prediction,side,half_width):
        if self.lane_transfer is None or self.lane_transfer[0]!=side:return prediction
        i=prediction['prior_event']
        if not 0<=i<len(self.decisions):return prediction
        prior=self.decisions[i]
        if prior.get('side')!=side or prior.get('landing_position_compensation',{}).get('offset_context')!='CREST_DESCENT':
            return prediction
        # Prediction is recomputed from raw samples, never from the revised target.
        base=prediction['midline_delta_m']+prediction['command_minus_sole_m']
        value=base+self.lane_transfer[1]
        if abs(value)>half_width:return prediction
        return {**prediction,'crest_transfer_m':self.lane_transfer[1],'bias_m':value}

    def _observed_goal(self,position,side,state,model,terrain,now,evidence=None):
        gait=self.gait;rotation=gait.frame;yaw=float(np.arctan2(rotation[1,0],rotation[0,0]))
        lateral=0.;lateral_bias=0.;prediction=None
        repeated=evidence.get('source_repeat') if evidence else None
        evidence_index=evidence.get('event_index') if evidence else None
        use_lateral_alignment=self._lateral_alignment_active(evidence_index)
        if not repeated and use_lateral_alignment and evidence and evidence.get('source_descending_transition'):
            local_position=gait._local(position)
            section=observe_lateral_section(self.lateral_depth_edges,gait.frame,gait.origin,local_position[0],now,gait.cfg['half_width_m'])
            if section is None:return None
            lateral=section.centre_case_y_m
            local_position[1]=lateral+gait.cfg['half_width_m']*(1 if side==0 else -1)
            position=gait._world(local_position)
            evidence={**evidence,'observed_lateral_reference':section.record(),'mapped_case_lane_y_m':float(local_position[1]),
                'lateral_position_formula':'MEASURED_SECTION_MIDLINE + ORIGINAL_SIGNED_HALF_WIDTH'}
            lateral_bias=float(np.clip(self.landing_lateral_offsets_m[side],-gait.cfg['half_width_m'],gait.cfg['half_width_m']))
            if self.same_foot_alignment and evidence.get('prior_transition_descending'):
                prediction=same_foot_lane_bias(self.touchdown_lanes,evidence['event_index'],side,lateral,gait.cfg['half_width_m'])
                if prediction is not None:
                    prediction=self._transfer_bias(prediction,side,gait.cfg['half_width_m'])
                    lateral_bias=prediction['bias_m']
        offset,length,width=source_footprint(model,state,side,rotation)
        context,forward,bias_revision=self._landing_bias(side,evidence)
        if repeated:context,forward,bias_revision=None,0.,0
        requested=(forward if evidence and evidence.get('source_descending_transition') else 0.)
        # Validate the measured physical landing centre with the unchanged
        # footprint contract. A calibrated command bias is not another observed
        # support centre and must not replace that geometric query.
        patch=terrain.foothold(position+offset,now,0.,length,width,yaw,np.empty((0,3)),.18,.5)
        if not patch.valid:return None
        applied=requested
        placement=patch.position-offset
        local=(model.sole_candidates(side)-state.feet[side])@state.foot_rotation[side]
        target=placement.copy();target[2]-=float((local@rotation.T)[:,2].min())
        target[2]+=gait.landing_surface_offset
        # Keep measured plane heights and the original surface offset intact.
        # Apply the calibrated displacement once, to the numeric reference only.
        vertical=self.touchdown_height_bias_m if evidence and evidence.get('source_descending_transition') else 0.
        target+=rotation[:,2]*vertical
        target+=rotation[:,0]*applied
        target+=rotation[:,1]*lateral_bias
        if repeated:target=gait._world(np.array(repeated['reference_case_m']))
        decision={'timestamp':now,'side':side,'source':'ORIGINAL_CASE_CONTINUOUS_OBSERVED_GOAL',
            'visual_goal_frame':'fixed_original_case','case_to_odom_rotation':gait.frame.tolist(),
            'case_to_odom_origin':gait.origin.tolist(),'observed_ground':patch.position.tolist(),
            'own_cad_foot_reference':target.tolist(),'observed_tread':evidence,
            'footprint_center_offset_m':offset.tolist(),'footprint_length_m':length,'footprint_width_m':width,
            'landing_position_compensation':{'requested_forward_m':requested,'applied_forward_m':applied,
                'geometric_centre_odom_m':np.asarray(position).tolist(),'lateral_m':lateral,'vertical_m':vertical,
                'same_foot_prediction':prediction,'lateral_reference_bias_m':lateral_bias,'lateral_bias_revision':int(self.lateral_offset_revisions[side]),
                'dynamic_enabled':self.dynamic_landing_compensation,'revision':self.offset_revision,
                'side_revision':bias_revision,'offset_context':context,
                'support_validated_at':'OBSERVED_PHYSICAL_LANDING_CENTRE',
                'support_validated':True,'calibration_source':'CAMERA_EDGE_AND_OWN_ENCODER_LANDING_RESIDUAL'},
            'accepted':True,'clock_reset':False,'original_step_period_s':gait.cfg['step_time_s']}
        if repeated:
            decision['source']='ORIGINAL_CASE_REPEAT_FROM_SECOND_TREAD'
            decision['landing_position_compensation'].update(dynamic_enabled=False,calibration_source=None)
        return gait._local(target),decision

    def _new_treads(self,state,model,terrain,now,goals):
        if self.floor_tail_queued:return []
        if self.fixed_v90 and len(goals)==22:
            # V90 source-course calibration. The two collection positions
            # are fixed numerical references, never live terrain observations.
            if now-self.gait.epoch+1e-8<self.fixed_v90['floor_queue_s']:return []
            tail=[]
            for side,xyz in enumerate(self.fixed_v90['floor_references_case_m']):
                goal=np.array(xyz,float)
                tail.append((goal,dict(timestamp=now,side=side,accepted=True,
                    source='V90_FIXED_GROUND_COLLECTION',source_original_floor_collect=True,
                    own_cad_foot_reference=self.gait._world(goal).tolist(),
                    clock_reset=False,observed_tread=None)))
            return tail
        output=[];previous=float(goals[-1][0]) if goals else float(self.gait._local(state.feet)[:,0].max())
        prior_geometry=self.decisions[-1].get('observed_tread') if self.decisions else None
        if prior_geometry and 'front_case_x_m' in prior_geometry and 'back_case_x_m' in prior_geometry:
            previous=float(prior_geometry.get('centre_case_x_m',.5*(prior_geometry['front_case_x_m']+prior_geometry['back_case_x_m'])))
        sections={lane:self._bands(terrain,lane,now)
            for lane in [self.gait.cfg['half_width_m'],-self.gait.cfg['half_width_m']]}
        for _ in range(32):
            index=len(goals)+len(output);side=index%2;lane=self.gait.cfg['half_width_m']*(1 if side==0 else -1)
            pair=entrance_indices(self.decisions+[d for _,d in output]) if self.entry_only else None
            repeating=bool(pair and index>pair[1])
            # Do not queue the repeating tail against a provisional second reference.
            if repeating and (pair[1]>=len(self.goals) or self.gait.engine.clock<self.gait.engine.events[pair[1]][0]):break
            # Ordered observed sections replace only robot.sections geometry.
            # The original action's midpoint/lane/order determine the target.
            candidates=[]
            prior=(output[-1][1].get('observed_tread') if output else self.decisions[-1].get('observed_tread') if self.decisions else None)
            for b in sections[lane]:
                if not b.back_is_boundary:continue
                last_height=output[-1][0][2] if output else goals[-1][2] if goals else 0.
                if last_height>.08 and abs(b.height_m)<.025:continue
                prior_height=prior.get('observed_height_case_m',last_height) if prior else last_height
                if abs(b.height_m-prior_height)>self.gait.source_stair_height+.025:continue
                band_front=b.front_x_m
                if prior and 'back_case_x_m' in prior and abs(b.height_m-prior_height)<.025:
                    # Refining a visible flat top must not repartition an
                    # already accepted segment when its near extent changes.
                    band_front=max(band_front,prior['back_case_x_m'])
                count=max(1,int(round((b.back_x_m-band_front)/self.gait.forward_stride)))
                for segment in range(count):
                    front=band_front+(b.back_x_m-band_front)*segment/count
                    back=band_front+(b.back_x_m-band_front)*(segment+1)/count
                    current_prior_plane=False
                    if prior and 'back_case_x_m' in prior:
                        old_width=prior.get('edge_bracket_width_m',[.04,.04])[-1]
                        uncertainty=.04+.5*(old_width+b.front_bracket_m)
                        if front>prior['back_case_x_m']+uncertainty:
                            current_prior_plane=observed_plane_interval(terrain,self.gait.frame,self.gait.origin,
                                lane,prior['back_case_x_m'],front,prior_height,now)
                            if not current_prior_plane:continue
                    if front>previous+.04 and back-front>=.23:candidates.append((b,front,back,current_prior_plane))
            if not candidates:break
            band,front,back,current_prior_plane=candidates[0];centre=.5*(front+back)
            position=self.gait._world(np.array([centre,lane,band.height_m]))
            history=goals+[p for p,_ in output]
            evidence={'event_index':index,'reason':'OBSERVED_TERRAIN_GEOMETRY','front_case_x_m':front,'back_case_x_m':back,
                'centre_case_x_m':centre,'observed_height_case_m':band.height_m,'case_lane_y_m':lane,
                'edge_bracket_width_m':[band.front_bracket_m,band.back_bracket_m],'position_formula':'(front + back) / 2',
                'current_prior_plane_observed':current_prior_plane,
                'source_descending_transition':bool(band.height_m<(output[-1][0][2] if output else goals[-1][2])-.08),
                'prior_transition_descending':bool(len(history)>=2 and history[-1][2]<history[-2][2]-.08),
                'target_owner':'ORIGINAL_WBC_ACTION_FUNCTION','vision_supplies':'GEOMETRY_ONLY'}
            if repeating:
                reference,meta=repeat_position(self.decisions,self.goals,index,side,self.gait)
                # The observation may reject a missing/incompatible support. It cannot
                # shift the repeated source position, switch feet or change timing.
                if not evidence['source_descending_transition'] or abs((back-front)-meta['stride_m'])>.025:break
                if abs(prior['observed_height_case_m']-band.height_m-meta['measured_drop_m'])>.025:break
                evidence['source_repeat']={**meta,'reference_case_m':reference.tolist()}
            result=self._observed_goal(position,side,state,model,terrain,now,evidence)
            if result is None:break
            output.append(result);previous=centre
        combined=goals+[p for p,_ in output]
        if self.fixed_v90:return output[:max(0,22-len(goals))]
        if len(combined)>=3 and combined[-1][2]<combined[-2][2]-.08 and combined[-1][2]>.08:
            tail=[]
            for x in original_collect_positions(combined,self.gait.cfg):
                side=(len(combined)+len(tail))%2;lane=self.gait.cfg['half_width_m']*(1 if side==0 else -1)
                ground=next((b for b in sections[lane] if abs(b.height_m)<.025
                    and b.front_x_m<x<b.back_x_m),None)
                if self.observed_exit_plane:
                    # Recognize a long return plane from its measured adjoining
                    # upper tread, independently of accumulated odometry height.
                    ground=observed_return_plane(sections[lane],self.gait.forward_stride,self.gait.source_stair_height)
                    if ground is not None:
                        nominal=original_collect_positions(combined,self.gait.cfg)
                        x=ground.front_x_m+.5*self.gait.forward_stride+(x-nominal[0])+self.exit_plane_forward_offset_m
                if ground is None:break
                position=self.gait._world(np.array([x,lane,ground.height_m]))
                result=self._observed_goal(position,side,state,model,terrain,now,
                    {'reason':'OBSERVED_RETURN_GROUND','back_is_boundary':ground.back_is_boundary,
                     'return_plane_forward_offset_m':self.exit_plane_forward_offset_m,
                     'return_plane_front_case_x_m':float(ground.front_x_m),
                     'return_plane_back_case_x_m':float(ground.back_x_m),
                     'return_plane_height_case_m':float(ground.height_m),
                     'return_plane_edge_bracket_m':[float(ground.front_bracket_m),float(ground.back_bracket_m)],
                     'target_owner':'ORIGINAL_WBC_COLLECT_ON_GROUND'})
                if result is None:break
                result[1]['observed_tread']['return_plane_base_goal_case_x_m']=float(result[0][0])
                result[1]['source_original_floor_collect']=True;tail.append(result)
            if len(tail)==len(original_collect_positions(combined,self.gait.cfg)):output+=tail
        return output

    def _build_preview(self):
        """Call the unchanged source on physical support, restoring commands."""
        engine=self.gait.engine;command_events=engine.events
        if self.geometric_support_preview:
            geometric=[]
            for index,(start,end,side,goal) in enumerate(command_events):
                calibration=self.decisions[index].get('landing_position_compensation',{})
                delta=np.array([calibration.get('applied_forward_m',0.),calibration.get('lateral_reference_bias_m',0.),0.])
                geometric.append((start,end,side,goal-delta))
            engine.events=geometric
        try:
            engine.preview=None;engine.build_preview(self.preview_initial_state)
        finally:
            engine.events=command_events

    def _publish(self,new,now,state):
        gait=self.gait;all_goals=self.goals+[goal for goal,_ in new]
        schedule=original_event_schedule(all_goals,gait.cfg)
        old=len(self.goals)
        if self.started and schedule.events[old][0]<gait.engine.clock:
            raise RuntimeError('Next stair was not observed before the original case event time')
        # The source constructor schedules the exact original times/sides.
        # Its known-course y=0 centre is replaced only by measured numeric
        # terrain coordinates, just as x/z are supplied by the visual goals.
        for i,(start,end,side,goal) in enumerate(schedule.events[old:],old):
            goal[1]=all_goals[i][1]
            gait.engine.events.append((start,end,side,goal))
        gait.engine.base_goal_y=[float(goal[1]) for goal in all_goals]
        gait.engine.end_time=schedule.end_time;gait.engine.descent_start_time=schedule.descent_start_time
        self.goals=all_goals
        self.floor_tail_queued|=any(d.get('source_original_floor_collect',False) for _,d in new)
        for i,(_,decision) in enumerate(new,old):
            event=gait.engine.events[i]
            decision.update(source_event_index=i,source_event_start_s=event[0],source_event_end_s=event[1])
            self.decisions.append(decision)
        # Original non-receding case preview has one initial state. Extending
        # camera-derived goals must not impose a new initial ZMP constraint
        # during single support or reset the ongoing motion clock.
        if self.preview_initial_state is None:
            self.preview_initial_state=SimpleNamespace(time=0.,com=gait._local(state.com).copy(),vel=(state.velocity@gait.frame).copy())
        self._build_preview()

    def _finish_second_measurement(self,pair,clock,now):
        """Apply a calibrated XY residual after the first flat-contact scoring window.

        The measured support and the original schedule remain fixed. Only a still
        fresh second-tread observation may receive this one-time refinement.
        """
        gait=self.gait
        first,index=pair
        start,end,side,previous=gait.engine.events[index]
        decision=self.decisions[index]
        if (self.second_trim_m is None or 'entry_trim_m' in decision or index not in self.refined_events
                or not gait.engine.events[first][1]+.15<clock<start):return False
        band=decision.get('observed_tread') or {}
        stamp=(band.get('observed_lateral_reference') or {}).get('timestamp_s')
        if stamp is None or not 0<=now-stamp<.5 or not band.get('source_descending_transition'):return False
        comp=decision['landing_position_compensation']
        x=comp['applied_forward_m']+float(self.second_trim_m[0])
        y=comp['lateral_reference_bias_m']+float(self.second_trim_m[1])
        if abs(x)>min(.15,.5*(band['back_case_x_m']-band['front_case_x_m'])) or abs(y)>gait.cfg['half_width_m']:
            raise ValueError('Second-tread refinement outside calibration limits')
        goal=previous.copy();goal[:2]+=self.second_trim_m
        update={**decision,'timestamp':now,'entry_trim_m':self.second_trim_m.tolist(),
            'position_refinement':'SECOND_TREAD_AFTER_FIRST_LANDING_WINDOW',
            'previous_reference':gait._world(previous).tolist(),'own_cad_foot_reference':gait._world(goal).tolist(),
            'landing_position_compensation':{**comp,'requested_forward_m':x,'applied_forward_m':x,'lateral_reference_bias_m':y}}
        self.goals[index]=goal;self.decisions[index]=update
        gait.engine.events[index]=(start,end,side,goal.copy())
        gait.engine.base_goal_y[index]=float(goal[1])
        self._build_preview()
        self.position_updates.append(update)
        return True

    def _refine_descent_position(self,pair,index,clock,now,state,model,terrain):
        """Late, sensor-calibrated correction of one future descending position."""
        ordinal=index-pair[0]+1
        trim=self.descent_refinements.get(ordinal)
        fresh_geometry=self._fresh_geometry_active(ordinal)
        if trim is None and fresh_geometry:trim=[0.,0.]
        if trim is None:return False
        decision=self.decisions[index]
        start,end,side,previous=self.gait.engine.events[index]
        delay=self.descent_refinement_release_s.get(ordinal,.15)
        if not np.isfinite(delay) or not .15<=delay<=.5:raise ValueError('Invalid visual refinement release')
        if 'descent_trim_m' in decision or not self.gait.engine.events[index-1][1]+delay<clock<start:return False
        trim=np.asarray(trim,float)
        if trim.shape!=(2,) or not np.isfinite(trim).all() or abs(trim[0])>.15 or abs(trim[1])>.085:
            raise ValueError('Invalid measured descent position refinement')
        evidence=decision.get('observed_tread') or {}
        if not evidence.get('source_descending_transition'):return False
        # The original target already passed the measured support/CAD check.
        # This adjusts only its calibrated command bias, preserving that geometry.
        comp=decision['landing_position_compensation']
        if not comp.get('support_validated'):return False
        goal=previous.copy()
        geometry_refresh_status='NOT_REQUESTED'
        if fresh_geometry:
            geometry_refresh_status='NO_MATCHING_CURRENT_SENSOR_BAND'
            old_centre=evidence.get('centre_case_x_m')
            if old_centre is None:
                geometry_refresh_status='NO_PRIOR_CENTRE_KEEP_VALIDATED_REFERENCE'
            else:
                lane=self.gait.cfg['half_width_m']*(1 if side==0 else -1)
                bands=[b for b in self._bands(terrain,lane,now) if b.back_is_boundary
                    and abs(b.height_m-evidence['observed_height_case_m'])<.06
                    and abs(.5*(b.front_x_m+b.back_x_m)-old_centre)<.20
                    and .23<=b.back_x_m-b.front_x_m<=.4]
            if old_centre is not None and bands:
                geometry_refresh_status='CURRENT_SENSOR_BANDS_FAILED_SUPPORT_VALIDATION'
                geometry_gain=float(self.fresh_descent_geometry_gains_by_ordinal.get(ordinal,1.))
                for band in sorted(bands,key=lambda b:abs(.5*(b.front_x_m+b.back_x_m)-old_centre)):
                    measured_centre=.5*(band.front_x_m+band.back_x_m)
                    centre=(measured_centre if ordinal in self.height_only_ordinals
                            else old_centre+geometry_gain*(measured_centre-old_centre))
                    measured_height=float(band.height_m)
                    mapped_height=float(evidence['observed_height_case_m']+geometry_gain*(measured_height-evidence['observed_height_case_m']))
                    fresh={**evidence,'event_index':index,'front_case_x_m':band.front_x_m,'back_case_x_m':band.back_x_m,
                        'centre_case_x_m':centre,'measured_centre_case_x_m':measured_centre,
                        'geometry_refresh_gain':geometry_gain,'observed_height_case_m':mapped_height,
                        'measured_height_case_m':measured_height,
                        'position_formula':'PRIOR_VALIDATED_GEOMETRY + GAIN * CURRENT_RGBD_DELTA',
                        'geometry_refresh_timestamp_s':now}
                    fresh.pop('source_repeat',None)
                    # Refresh geometry at the original signed lane only. The
                    # calibrated per-ordinal trim below remains the sole XY
                    # command correction; do not add the shared descent bias
                    # a second time while replacing a repeated source target.
                    geometry_only={**fresh,'source_descending_transition':False}
                    result=self._observed_goal(self.gait._world(np.array([centre,lane,band.height_m])),
                        side,state,model,terrain,now,geometry_only)
                    if result is None:continue
                    goal,fresh_decision=result
                    # The footprint is checked on the actual visible surface.
                    # Blend its CAD-corrected height in the original case frame.
                    fresh['measured_reference_z_m']=float(goal[2])
                    goal[2]=previous[2]+geometry_gain*(goal[2]-previous[2])
                    fresh['mapped_reference_z_m']=float(goal[2])
                    if ordinal in self.height_only_ordinals:
                        goal[:2]=previous[:2]
                        fresh['position_formula']='KEEP_REPEAT_XY_BLEND_MEASURED_CAD_HEIGHT'
                    fresh_decision['observed_tread']=fresh
                    comp=fresh_decision['landing_position_compensation']
                    comp.update(requested_forward_m=0.,applied_forward_m=0.,lateral_reference_bias_m=0.,
                        dynamic_enabled=False,offset_context=None,calibration_source='CURRENT_RGBD_GEOMETRY_ONLY')
                    decision={**decision,**fresh_decision}
                    geometry_refresh_status='CURRENT_RGBD_GEOMETRY_GAINED_UPDATE'
                    break
        total_x=comp.get('applied_forward_m',0.)+float(trim[0])
        total_y=comp.get('lateral_reference_bias_m',0.)+float(trim[1])
        if abs(total_x)>.15 or abs(total_y)>self.gait.cfg['half_width_m']:return False
        goal[:2]+=trim
        if self.fixed_v90 and str(ordinal) in self.fixed_v90['offsets_from_v90_m']:
            delta=np.array(self.fixed_v90['offsets_from_v90_m'][str(ordinal)],float)
            goal[:2]+=delta
            total_x+=delta[0]
            total_y+=delta[1]
            decision={**decision,'fixed_offset_from_v90_xy_m':delta.tolist()}
        update={**decision,'timestamp':now,'descent_trim_m':trim.tolist(),
            'source':'ORIGINAL_CASE_MEASURED_DESCENT_REFINEMENT',
            'position_refinement':'MEASURED_DESCENT_AFTER_PREVIOUS_LANDING_WINDOW',
            'descent_ordinal':ordinal,'geometry_refresh_status':geometry_refresh_status,
            'previous_reference':self.gait._world(previous).tolist(),
            'own_cad_foot_reference':self.gait._world(goal).tolist(),
            'landing_position_compensation':{**comp,'requested_forward_m':total_x,'applied_forward_m':total_x,
                'lateral_reference_bias_m':total_y}}
        if 'fixed_offset_from_v90_xy_m' in update:
            update['source']='V90_FIXED_DISTANCE'
            update['landing_position_compensation']['calibration_source']='FIXED_SOURCE_COURSE'
        self.goals[index]=goal;self.decisions[index]=update
        self.gait.engine.events[index]=(start,end,side,goal.copy())
        self.gait.engine.base_goal_y[index]=float(goal[1])
        self._build_preview();self.position_updates.append(update)
        return True

    def _refresh_return_ground_position(self,index,clock,now,state,model,terrain):
        """Refresh one unstarted floor-collection X target from the same RGB-D plane."""
        if not (self.refresh_return_ground_geometry and self.observed_exit_plane):return False
        gait=self.gait
        start,end,side,previous=gait.engine.events[index]
        decision=self.decisions[index]
        evidence=decision.get('observed_tread') or {}
        if not decision.get('source_original_floor_collect') or start<=clock:return False
        base_front=evidence.get('return_plane_front_case_x_m')
        base_height=evidence.get('return_plane_height_case_m')
        base_goal_x=evidence.get('return_plane_base_goal_case_x_m')
        if any(value is None or not np.isfinite(value) for value in (base_front,base_height,base_goal_x)):
            return False
        lane=gait.cfg['half_width_m']*(1 if side==0 else -1)
        ground=observed_return_plane(self._bands(terrain,lane,now),gait.forward_stride,gait.source_stair_height)
        if ground is None or abs(float(ground.height_m)-float(base_height))>.025:return False
        measured_delta=float(ground.front_x_m)-float(base_front)
        # Reject a different edge/plane or a large camera-pose discontinuity.
        if not np.isfinite(measured_delta) or abs(measured_delta)>.05:return False
        proposed_shift=float(np.clip(.25*measured_delta,-.010,.010))
        current_x=float(previous[0])
        current_shift=current_x-float(base_goal_x)
        if abs(proposed_shift-current_shift)<.0015:return False
        candidate_position=gait._world(np.array([float(base_goal_x)+proposed_shift,previous[1],float(ground.height_m)]))
        refresh={'base_front_case_x_m':float(base_front),'measured_front_case_x_m':float(ground.front_x_m),
            'measured_height_case_m':float(ground.height_m),'measured_delta_x_m':measured_delta,
            'gain':.25,'applied_delta_x_m':proposed_shift,'max_applied_delta_x_m':.010,
            'edge_bracket_m':[float(ground.front_bracket_m),float(ground.back_bracket_m)],
            'timestamp_s':float(now),'same_return_plane_validated':True}
        updated_evidence={**evidence,'return_plane_latest_front_case_x_m':float(ground.front_x_m),
            'return_plane_latest_height_case_m':float(ground.height_m),'return_plane_refresh':refresh}
        result=self._observed_goal(candidate_position,side,state,model,terrain,now,updated_evidence)
        if result is None:return False
        _,fresh_decision=result
        # This experiment changes only the forward reference; preserve the
        # source target's lateral lane and measured floor-height reference.
        goal=previous.copy()
        goal[0]=float(base_goal_x)+proposed_shift
        update={**decision,**fresh_decision,'observed_tread':updated_evidence,'timestamp':float(now),
            'source':'CURRENT_RGBD_RETURN_PLANE_POSITION_REFRESH',
            'position_refinement':'SAME_PLANE_RGBD_BEFORE_ORIGINAL_FLOOR_COLLECT',
            'return_plane_refresh':refresh,'previous_reference':gait._world(previous).tolist(),
            'own_cad_foot_reference':gait._world(goal).tolist(),
            'source_original_floor_collect':True,'source_event_index':index,
            'source_event_start_s':start,'source_event_end_s':end}
        self.goals[index]=goal;self.decisions[index]=update
        gait.engine.events[index]=(start,end,side,goal.copy())
        self._build_preview();self.position_updates.append(update)
        return True

    def _refine_next_position(self,state,model,terrain,now):
        """Refresh only the source action's next terrain position in double support."""
        if not self.started:return False
        gait=self.gait;clock=now-gait.epoch-gait.engine.clock_delay
        _,active=gait.engine.plan(clock)
        if active:return False
        index=next((i for i,event in enumerate(gait.engine.events) if event[0]>clock),None)
        if index is None or index<2:return False
        if self._refresh_return_ground_position(index,clock,now,state,model,terrain):return True
        if self.entry_only:
            pair=entrance_indices(self.decisions)
            if pair and index>pair[1]:
                return self._refine_descent_position(pair,index,clock,now,state,model,terrain)
            if pair and index==pair[1] and self.second_trim_m is not None and index in self.refined_events:
                return self._finish_second_measurement(pair,clock,now)
        side=gait.engine.events[index][2]
        old=self.decisions[index].get('observed_tread') or {}
        _,_,revision=self._landing_bias(side,old)
        lateral_active=self._lateral_alignment_active(index)
        if lateral_active:revision=(revision,int(self.lateral_offset_revisions[side]))
        if index in self.refined_events and self.refined_offset_revision.get(index,0)==revision:
            if not lateral_active or not old.get('source_descending_transition'):return False
            section=observe_lateral_section(self.lateral_depth_edges,gait.frame,gait.origin,old['centre_case_x_m'],now,gait.cfg['half_width_m'])
            previous_section=old.get('observed_lateral_reference')
            if section is None or previous_section is None:return False
            if abs(section.centre_case_y_m-previous_section['centre_case_y_m'])<=max(.001,section.uncertainty_m):return False
        if 'observed_height_case_m' not in old:return False
        start,end,side,previous=gait.engine.events[index]
        lane=gait.cfg['half_width_m']*(1 if side==0 else -1);candidates=[]
        for band in self._bands(terrain,lane,now):
            if not band.back_is_boundary or abs(band.height_m-old['observed_height_case_m'])>=.025:continue
            count=max(1,int(round((band.back_x_m-band.front_x_m)/gait.forward_stride)))
            for segment in range(count):
                front=band.front_x_m+(band.back_x_m-band.front_x_m)*segment/count
                back=band.front_x_m+(band.back_x_m-band.front_x_m)*(segment+1)/count
                centre=.5*(front+back)
                uncertainty=.04+.5*(sum(old['edge_bracket_width_m'])+band.front_bracket_m+band.back_bracket_m)
                previous_centre=old.get('centre_case_x_m',previous[0])
                if back-front>=.23 and abs(centre-previous_centre)<=uncertainty:
                    candidates.append((abs(centre-previous_centre),band,front,back))
        for _,band,front,back in sorted(candidates,key=lambda item:item[0]):
            centre=.5*(front+back)
            evidence={'event_index':index,'reason':'CURRENT_OBSERVED_TERRAIN_POSITION','front_case_x_m':front,'back_case_x_m':back,
                'centre_case_x_m':centre,'observed_height_case_m':band.height_m,'case_lane_y_m':lane,
                'edge_bracket_width_m':[band.front_bracket_m,band.back_bracket_m],
                'source_descending_transition':bool(index>0 and band.height_m<gait.engine.events[index-1][3][2]-.08),
                'prior_transition_descending':bool(index>1 and gait.engine.events[index-1][3][2]<gait.engine.events[index-2][3][2]-.08),
                'position_formula':'(front + back) / 2','target_owner':'ORIGINAL_WBC_ACTION_FUNCTION','vision_supplies':'GEOMETRY_ONLY'}
            result=self._observed_goal(gait._world(np.array([centre,lane,band.height_m])),side,state,model,terrain,now,evidence)
            if result is None:continue
            goal,decision=result;self.refined_events.add(index)
            self.refined_offset_revision[index]=revision
            if np.linalg.norm(goal-self.goals[index])<1e-6:return False
            decision.update(source_event_index=index,source_event_start_s=start,source_event_end_s=end,
                position_refinement='CURRENT_RGBD_BEFORE_SOURCE_EVENT',previous_reference=gait._world(previous).tolist())
            self.goals[index]=goal;self.decisions[index]=decision
            gait.engine.events[index]=(start,end,side,goal.copy())
            gait.engine.base_goal_y[index]=float(goal[1])
            self._build_preview()
            self.position_updates.append(decision)
            return True
        return False

    def update(self,state,model,raw,loads,terrain,now,can_step,direction,goal_distance,policy_feet):
        if self.gait is None:
            if not np.asarray(raw).all() or min(R[2,2] for R in state.foot_rotation)<.995:
                return None,{'phase':'WAIT_MEASURED_FLAT_DOUBLE_SUPPORT'}
            floor=np.mean([model.sole_force_points(side)[:,2].mean() for side in range(2)])
            origin=np.r_[model.body_position(model.body_id('pelvis'))[:2],floor]
            self.gait=SourceStairGait(state,now,self.names,origin,self.executor)
        gait=self.gait
        if can_step and terrain is not None and now-self.last_plan>=.08:
            self.last_plan=now
            if not self.started:
                initial=[]
                for side,x in enumerate(gait.initial_forward_targets):
                    position=gait._world(np.array([x,gait.cfg['half_width_m']*(1 if side==0 else -1),0.]))
                    result=self._observed_goal(position,side,state,model,terrain,now)
                    if result is None:break
                    initial.append(result)
                if len(initial)==len(gait.initial_forward_targets):
                    treads=self._new_treads(state,model,terrain,now,[p for p,_ in initial])
                    if treads:
                        gait.epoch=float(now);gait.engine.initial_feet=gait._local(state.feet)
                        self._publish(initial+treads,now,state)
                        self.started=True;self.confirmed_at=float(now)
            else:
                new=self._new_treads(state,model,terrain,now,self.goals)
                if new:self._publish(new,now,state)
                self._refine_next_position(state,model,terrain,now)
        if not self.started:return None,{'phase':'WAIT_VISUAL_FIRST_STAIR','first_stair_confirmed':False}
        if not self.floor_tail_queued and now-gait.epoch-gait.engine.clock_delay>=gait.engine.end_time-1.5:
            raise RuntimeError('Next terrain was not observed before the original case event time')
        ref=gait.update(now,state,raw,loads)
        clock=gait.engine.clock;_,active=gait.engine.plan(clock)
        self.phase='LIFT' if active else 'SHIFT' if clock<gait.cfg['settle_s'] else 'DOUBLE_SUPPORT'
        for i,(_,end,side,goal) in enumerate(gait.engine.events):
            if i not in self.loaded_events and clock>=end and raw[side] and loads[side]>5.:
                if np.linalg.norm(state.feet[side]-gait._world(goal))<.03:self.loaded_events.add(i)
        self.completed_steps=len(self.loaded_events);ref.completed_steps=self.completed_steps
        ref.phase=self.phase;ref.ready=bool(not active and clock>=gait.engine.end_time-1.5 and np.asarray(raw).all())
        diagnostic={'phase':self.phase,'completed_steps':self.completed_steps,'first_stair_confirmed':True,
            'first_stair_confirmed_at_s':self.confirmed_at,'original_cadence':True,'single_epoch_s':gait.epoch,
            'source_clock_s':clock,'source_event_count':len(gait.engine.events),
            'source_active_event_index':active[0] if active else None,
            'original_step_period_s':gait.cfg['step_time_s'],'last_decision':self.decisions[-1] if self.decisions else None}
        diagnostic['preview_initial_state']='FIRST_VISUAL_CONFIRMATION_UNCHANGED'
        diagnostic['visual_position_refinements']=len(self.position_updates)
        diagnostic['dynamic_landing_compensation']=self.dynamic_landing_compensation
        diagnostic['visual_landing_forward_offset_m']=self.landing_forward_offset_m
        diagnostic['visual_landing_offset_revision']=self.offset_revision
        diagnostic['visual_landing_offsets_by_side_m']=self.landing_offsets_by_side.tolist()
        diagnostic['visual_landing_offsets_by_terrain_transition_m']=dict(self.landing_context_offsets_m)
        diagnostic['source_preview_position_input']='OBSERVED_GEOMETRIC_SUPPORT' if self.geometric_support_preview else 'COMPENSATED_REFERENCE_POSITION'
        return ref,diagnostic
