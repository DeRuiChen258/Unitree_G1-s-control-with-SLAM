"""Independent motion/extrinsic/depth audit. No outputs return to the actor."""
import json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
import visual_control
import visual_navigation
from .runtime import tensor


class CameraAudit:
    def __init__(self,robot,cameras,output):
        self.robot=robot;self.cameras=cameras;self.output=Path(output);self.rows=[]
        model=Path(__file__).resolve().parents[1]/"assets/generated/g1_cad_dynamics.xml"
        self.model=visual_control.RigidModel(str(model))
        self.order=[robot.joint_names.index(n) for n in self.model.names]
        self.body_ids={name:robot.body_names.index(body) for name,_,body,_,_ in cameras}

    def sample(self, timestamp):
        robot=self.robot
        p=tensor(robot.data.root_pos_w)[0].cpu().numpy();q=tensor(robot.data.root_quat_w)[0].cpu().numpy()
        joints=tensor(robot.data.joint_pos)[0].cpu().numpy()[self.order]
        self.model.update(p,q[[3,0,1,2]].astype(float),np.zeros(3),np.zeros(3),joints.astype(float),np.zeros(29))
        boxes=self.model.self_geometry_boxes()
        for name,cam,_,mount,pitch in self.cameras:
            body=self.body_ids[name]
            bp=tensor(robot.data.body_link_pos_w)[0,body].cpu().numpy()
            br=Rotation.from_quat(tensor(robot.data.body_link_quat_w)[0,body].cpu().numpy())
            cp=tensor(cam.data.pos_w)[0].cpu().numpy()
            cr=Rotation.from_quat(tensor(cam.data.quat_w_world)[0].cpu().numpy())
            mount_rotation=Rotation.from_euler("y",pitch) if np.isscalar(pitch) else Rotation.from_quat(pitch)
            expected=br*mount_rotation
            row={"timestamp":timestamp,"camera":name,"position_error_m":float(np.linalg.norm(cp-bp-br.apply(mount))),
                 "orientation_error_rad":float((expected.inv()*cr).magnitude()),"actual_camera_position":cp.tolist()}
            depth=tensor(cam.data.output["distance_to_image_plane"])[0,:,:,0].cpu().numpy()[::8,::8]
            k=tensor(cam.data.intrinsic_matrices)[0].cpu().numpy()
            y,x=np.mgrid[0:depth.shape[0],0:depth.shape[1]];x=x*8;y=y*8
            optical=np.stack(((x+.5-k[0,2])*depth/k[0,0],(y+.5-k[1,2])*depth/k[1,1],depth),axis=-1)
            optical_to_body=np.array([[0,0,1],[-1,0,0],[0,-1,0.]])
            points=cr.apply(optical.reshape(-1,3)@optical_to_body.T)+cp
            valid=np.isfinite(depth.ravel())&(depth.ravel()>=.08)
            points[~valid]=np.nan
            points=visual_navigation.filter_self(np.ascontiguousarray(points,np.float32),boxes)
            # Independent scene-side clear-floor calibration ROI, used ONLY
            # here. No selection on measured height, so height bias is visible.
            mask=np.isfinite(points).all(axis=1)&(points[:,0]>-.5)&(points[:,0]<1.5)&(abs(points[:,1])<.5)
            error=points[mask,2]-.001
            row["clear_floor_roi_samples"]=int(error.size)
            if error.size:
                row["clear_floor_roi_rmse_m"]=float(np.sqrt(np.mean(error*error)))
                row["clear_floor_roi_p95_abs_error_m"]=float(np.percentile(abs(error),95))
            self.rows.append(row)

    def close(self):
        self.output.mkdir(parents=True,exist_ok=True)
        (self.output/"camera_motion_depth.json").write_text(json.dumps(self.rows,indent=2))
        report={"scope":"Independent true-link mount and rendered optical-depth calibration; no GT actor input",
                "samples":len(self.rows),"maximum_mount_position_error_m":max((r["position_error_m"] for r in self.rows),default=None),
                "maximum_mount_orientation_error_rad":max((r["orientation_error_rad"] for r in self.rows),default=None)}
        (self.output/"summary.json").write_text(json.dumps(report,indent=2))
