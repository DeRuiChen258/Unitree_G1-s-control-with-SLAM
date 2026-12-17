"""FTP wrist and finger references for the existing bilateral WBC task."""
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation as R

from .pick_reference import PickReference, smooth
from simulation.ftp_frames import OFFSETS,OUTPUT

ROOT=Path(__file__).resolve().parents[2]


def load_table():
    data=json.loads((ROOT/'configs/inspire_wrap_table.json').read_text())
    return {int(k):v for k,v in data.items() if v['geometry_ok'] and
            min(v['gap_mm'].values())>=0 and max(v['thumb_dot'])<0}


class FtpPick(PickReference):
    ik_model=OUTPUT
    orientation_scale=.12
    support_load=0.
    local_centers=np.zeros((2,3))

    def __init__(self,model,center,now,diameter,table):
        super().__init__(model,center,now,centered=True)
        if not .06<=diameter<=.10:
            raise ValueError('Unsupported observed diameter')
        # Round outward to an available collision-checked opening.
        mm=min(k for k in table if k>=diameter*1000-1.e-8)
        self.diameter=mm/1000
        pose=table[mm]
        self.wrap=np.array([pose['angles_rad'][f'right_{j}_joint'] for j in
                            ('thumb_1','thumb_2','index_1','middle_1','ring_1','little_1')])
        # Wrist offsets use cup center as in InspireGrip, with extra clearance for the little finger.
        self.initial_rot=[R.from_matrix(model.rotation(body)) for body in self.ids]
        self.wall=np.r_[-np.array(pose["center_xy_m"])-.002,.012]
        self.force_target=min(3.2,.26/self.diameter)
        self.pressure=np.zeros(5)
        self.trim=np.zeros(5)
        self.turn=R.from_euler('z',np.arctan2(self.yaw[1],self.yaw[0])+np.deg2rad([[60],[16]]))
        self.feedback_stamp=-1.
        self.wrist_trim=np.zeros((2,3))
        self.rot_trim=np.zeros((2,3))
        self.load_trim=0.
        self.grip_ready_since=None
        self.rot_left=0.
        self.prepare_left=0.
        self.under=0.
        self.hold_center=self.object.copy()
        self.lifted_cup_z=float(self.object[2])+.145
        self.under_xy_offset=np.zeros(2)
        self.under_calibrated=False
        self.last_ref=now
        self.last_seen=None
        self.fingers=np.r_[np.full(6,.21),.95,np.full(5,.21)]

    def offsets(self,model):
        return self.local_centers

    def tactile(self,now,forces,dt):
        # Norms of the digit sensors and downward force on the upturned palm.
        self.feedback_stamp=now
        a=dt/(.025+dt)
        self.pressure+=a*(np.asarray(forces[:5])-self.pressure)
        self.support_load+=a*(float(forces[5])-self.support_load)

    def wrist_rotation(self,side):
        if side:
            return self.turn[1].as_matrix()
        tilt=R.from_euler('x',.065)*R.from_quat([-.5,.5,-.5,.5])
        aim=self.turn[0]*R.from_euler('z',np.deg2rad(15)*(1-self.under))*tilt
        delta=aim*self.initial_rot[0].inv()
        return (R.from_rotvec(self.rot_left*delta.as_rotvec())*self.initial_rot[0]).as_matrix()

    def stance(self,now,feet,rotations,com):
        # Keep waist_pitch torque well inside the 25 Nm actuator limit:
        # share approach pitch with the 88 Nm hips + forward CoM shift inside
        # double support, then straighten torso and lower slightly so both arms
        # comfortably reach ROLL_UNDER and BASE_SUPPORT within the 0.38 m arm span.
        import visual_control as native
        if not hasattr(self,'shift'):
            faces=native.support_polygon(feet,rotations,np.ones(2,np.int32))
            slack=faces[:,2]-faces[:,:2]@com[:2]-.025
            rate=faces[:,:2]@self.yaw
            self.shift=float(np.clip(np.min(slack[rate>1e-6]/rate[rate>1e-6]),0.,.045))
        u=smooth((now-self.start)/3.2)
        transfer_u=smooth((now-self.transfer)/1.1) if hasattr(self,'transfer') else 0.
        pel_pitch=(.24-.17*transfer_u)*u
        tor_pitch=(.42-.25*transfer_u)*u
        dz=(-.070-.020*transfer_u)*u
        fwd=self.shift*(1.-.33*transfer_u)*u
        base=R.from_euler('z',np.arctan2(self.yaw[1],self.yaw[0]))
        pelvis=(base*R.from_euler('y',pel_pitch)).as_matrix()
        torso=(base*R.from_euler('y',tor_pitch)).as_matrix()
        return pelvis,torso,com+np.r_[fwd*self.yaw,dz]

    def frame_targets(self,wrists):
        self.wrist_reference=wrists.copy()
        points=[]
        names=[]
        for i,side in enumerate(('left','right')):
            start=self.initial_rot[i]
            delta=R.from_matrix(self.wrist_rotation(i))*start.inv()
            blend=1. if i==0 else smooth((self.now-self.start)/2.8)
            current=R.from_rotvec(blend*delta.as_rotvec())*start
            trimmed=R.from_rotvec(self.rot_trim[i])*current
            points.extend(wrists[i]+trimmed.apply(OFFSETS))
            names.extend(f'{side}_ftp_frame_{k}' for k in range(len(OFFSETS)))
        return np.asarray(points),names

    def update(self,model,now):
        self.now=now
        t=now-self.start
        align=smooth(t/3.2)
        close=smooth((t-4.85)/1.8)
        if close==1 and self.lift_start is None:
            if np.all(self.pressure>.25) and now-self.feedback_stamp<.02:
                if self.grip_ready_since is None:
                    self.grip_ready_since=now
                elif now-self.grip_ready_since>=.15:
                    self.lift_start=now
                    # Clear any downward trim windup so vertical lift starts immediately.
                    self.wrist_trim[1,2]=max(0.,float(self.wrist_trim[1,2]))
            else:
                self.grip_ready_since=None
        elapsed=0. if self.lift_start is None else now-self.lift_start
        lift=smooth(elapsed/1.5)
        # Lift strictly vertically off the table before any horizontal retraction
        # or sliding the upturned left palm underneath.
        if (not hasattr(self,'transfer') and lift==1 and hasattr(self,'current_cup') and
            0<=now-self.current_cup_timestamp<.3 and self.current_cup[2]-self.object[2]>.095):
            self.transfer=now
            self.lifted_cup_z=float(self.current_cup[2])
        transfer=now-getattr(self,'transfer',now)
        retract=smooth(transfer/1.05)
        self.hold_center=self.object+np.r_[-.125*retract*self.yaw,0.]
        if (hasattr(self,'transfer') and retract==1 and not self.under_calibrated and
            hasattr(self,'current_cup') and 0<=now-self.current_cup_timestamp<.3):
            self.under_xy_offset=np.clip(self.current_cup[:2]-self.hold_center[:2],-.025,.025)
            self.lifted_cup_z=float(self.current_cup[2])
            self.under_calibrated=True
        # Rotate left palm upturned at standby during lift, drop to under-cup Z while
        # still 34 cm to the side, then slide horizontally under the lifted cup base.
        self.rot_left=smooth((elapsed-.15)/.90)
        self.prepare_left=smooth(transfer/1.05)
        self.under=smooth((transfer-1.10)/1.0)
        support=smooth((transfer-2.15)/.80)
        self.phase=('BASE_SUPPORT' if support==1 else 'ROLL_UNDER' if self.under else
                    'LIFT' if self.lift_start is not None else 'CLOSE' if close else 'ALIGN')
        opened=np.r_[self.wrap[0],np.zeros(5)]
        self.fingers[:6]=.21*(1-align)
        self.fingers[6:]=np.r_[.95,np.full(5,.21)]*(1-align)+opened*align
        self.fingers[7:]+=close*(self.wrap[1:]+.06+self.trim)
        self.fingers[7:]=np.clip(self.fingers[7:],0,[.5864]+[1.4381]*4)
        dt=now-self.last_ref
        self.last_ref=now
        if support>.5 and 0<dt<=.01 and now-self.feedback_stamp<.02:
            self.load_trim=float(np.clip(self.load_trim+dt*np.clip(.018*(1.65-self.support_load),-.012,.012),-.015,.022))
        # Rotate above and outside the cup, drop to wall height while clear of the bore, then slide in.
        drop=smooth((t-2.8)/1.1)
        inward=smooth((t-3.6)/1.25)
        right=self.wall+np.array([-.075*(1-inward),-.08*(1-inward),.06*(1-drop)])+[0,0,.125*lift-.45*max(0.,self.load_trim)]
        # Keep upturned left hand well above table and below lifted cup base
        # throughout ROLL_UNDER, then lift cleanly into cup base with palm centered.
        observed_lift=float(np.clip(self.lifted_cup_z-self.object[2],.095,.150))
        z_under=.012
        z_contact=observed_lift-.072
        left=[-.028,.34+(.168-.34)*self.under,z_under+(z_contact-z_under)*support+self.load_trim]
        wrists=self.hold_center+self.turn.apply([left,right])
        wrists[0,:2]+=self.under_xy_offset
        reference=self.initial+align*(wrists-self.initial)
        standby=self.initial[0]+align*np.array([0.,0.,.025])
        reference[0]=standby+self.prepare_left*(reference[0]-standby)
        if 0<dt<=.01:
            err_r=reference[1]-model.body_position(self.ids[1])
            if t>4.85 and self.lift_start is None and not np.any(self.pressure>.1):
                self.wrist_trim[1]=np.clip(self.wrist_trim[1]+dt*np.clip(err_r,-.04,.04),[-.025,-.025,-.012],[.025,.025,.025])
            elif self.lift_start is not None and not hasattr(self,'transfer'):
                self.wrist_trim[1,2]=float(np.clip(self.wrist_trim[1,2]+dt*np.clip(err_r[2],0.,.03),0.,.030))
            # Integral orientation trim from own-encoder FK compensates unmodeled cup roll torque.
            if self.lift_start is not None:
                rot_err_r=(R.from_matrix(self.wrist_rotation(1))*R.from_matrix(model.rotation(self.ids[1])).inv()).as_rotvec()
                self.rot_trim[1]=np.clip(self.rot_trim[1]+dt*2.4*np.clip(rot_err_r,-.6,.6),-1.1,1.1)
            if self.rot_left>.8:
                rot_err_l=(R.from_matrix(self.wrist_rotation(0))*R.from_matrix(model.rotation(self.ids[0])).inv()).as_rotvec()
                self.rot_trim[0]=np.clip(self.rot_trim[0]+dt*1.6*np.clip(rot_err_l,-.4,.4),-.6,.6)
            if self.under>0 and self.support_load<.3:
                err_l=reference[0]-model.body_position(self.ids[0])
                self.wrist_trim[0]=np.clip(self.wrist_trim[0]+dt*np.clip(err_l,-.03,.03),-.025,.025)
        reference+=self.wrist_trim
        return reference

    def squeeze_reference(self,model,wrists,now):
        return wrists

    def observe_load(self,model,now,torque):
        self.side_force=self.pressure.copy()
        if self.phase!='ALIGN' and now-self.feedback_stamp<.02:
            dt=max(0.,min(.01,now-getattr(self,'last_adjust',now)))
            self.trim=np.clip(self.trim+dt*np.clip(.15*(self.force_target-self.pressure),-.15,.18),-.06,[.25,.34,.34,.34,.49])
        self.last_adjust=now

    def observe_cup(self,now,stamp,center,tracking,centers):
        expected_xy=self.hold_center[:2]+self.under_xy_offset
        valid=(self.phase=='BASE_SUPPORT' and tracking and center is not None and
               0<=now-stamp<.25 and 0<=now-self.feedback_stamp<.02 and
               center[2]-self.object[2]>.09 and np.linalg.norm(center[:2]-expected_xy)<.055
               and self.support_load>1. and np.all(self.pressure>.05))
        if not valid:
            self.observed_since=self.last_seen=None
            self.observed_hold_s=0.
            return False
        if self.last_seen is None or not 0<=stamp-self.last_seen<=.16:
            self.observed_since=stamp
        self.last_seen=stamp
        self.observed_hold_s=stamp-self.observed_since
        return True
