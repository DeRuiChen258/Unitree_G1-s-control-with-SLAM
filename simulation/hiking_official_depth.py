"""Sensor-side Newton geometry bridge to the unmodified official Warp ray kernel.

Scene geometry/poses stay inside this simulated camera. Only optical depth leaves
the sensor. The official per-mesh minimum hit distance is preserved, rather than
discarding a globally nearest self hit and fabricating a far return behind it.
"""
import hashlib
import importlib.util
import json
from pathlib import Path
import sys
import numpy as np
from scipy.spatial.transform import Rotation
import warp as wp

ROOT=Path(__file__).resolve().parents[1]


def official_kernel():
    path=ROOT/'.deps/InstinctLab/source/instinctlab/instinctlab/utils/warp/kernels.py'
    name='hiking_original_warp_kernels'
    if name not in sys.modules:
        spec=importlib.util.spec_from_file_location(name,path)
        module=importlib.util.module_from_spec(spec);sys.modules[name]=module;spec.loader.exec_module(module)
    return sys.modules[name].raycast_mesh_kernel_grouped_transformed


def box_mesh(half):
    points=np.array([[x,y,z] for x in [-1.,1.] for y in [-1.,1.] for z in [-1.,1.]],np.float32)*half
    faces=np.array([[0,1,3],[0,3,2],[4,6,7],[4,7,5],[0,4,5],[0,5,1],
                    [2,3,7],[2,7,6],[0,2,6],[0,6,4],[1,5,7],[1,7,3]],np.int32)
    return points,faces.ravel()


class OfficialGroupedDepthSensor:
    def __init__(self,camera,output,exclude_parent_body=None):
        from evaluation.runtime import tensor
        import newton
        # Force camera initialization and synchronize its renderer's actual geometry/poses.
        _=camera.data
        self.camera=camera; self.backend=camera._renderer.backend; model=self.backend.model
        self.device=model.shape_transform.device;self.kernel=official_kernel();self.tensor=tensor
        types=model.shape_type.numpy();flags=model.shape_flags.numpy();scales=model.shape_scale.numpy()
        self.locals=model.shape_transform.numpy();self.owners=model.shape_body.numpy()
        self.meshes=[];self.indices=[];included=[];excluded=[]
        for i,label in enumerate(model.shape_label):
            if not (int(flags[i]) & int(newton.ShapeFlags.VISIBLE)):continue
            # Public release aux_mesh_and_link_names explicitly excludes torso_link_rev_1_0.
            if '/Robot/' in label and 'torso_link_rev_1_0' in label:
                excluded.append(label);continue
            if exclude_parent_body and '/Robot/'+exclude_parent_body+'/' in label:
                excluded.append(label);continue
            if int(types[i]) in [int(newton.GeoType.MESH),int(newton.GeoType.CONVEX_MESH)]:
                source=model.shape_source[i]
                vertices=source.vertices.numpy() if hasattr(source.vertices,'numpy') else np.asarray(source.vertices)
                indices=source.indices.numpy() if hasattr(source.indices,'numpy') else np.asarray(source.indices)
                vertices=np.asarray(vertices,np.float32)*scales[i]
                indices=np.asarray(indices,np.int32).ravel()
            elif int(types[i])==int(newton.GeoType.BOX):
                vertices,indices=box_mesh(scales[i])
            else:
                raise ValueError('Unimplemented exact visible camera geometry: '+label+' type='+str(types[i]))
            self.meshes.append(wp.Mesh(points=wp.array(vertices,dtype=wp.vec3,device=self.device),
                                       indices=wp.array(indices,dtype=wp.int32,device=self.device)))
            self.indices.append(i);included.append(label)
        if not self.meshes:raise ValueError('No actual visible meshes for official camera')
        self.ids=wp.array([mesh.id for mesh in self.meshes],dtype=wp.uint64,device=self.device)
        self.groups=wp.zeros(64*36,dtype=wp.int32,device=self.device)
        self.group_indices=wp.array(np.arange(len(self.meshes),dtype=np.int32),dtype=wp.int32,device=self.device)
        self.slices=wp.array([0,len(self.meshes)],dtype=wp.int32,device=self.device)
        k=tensor(camera.data.intrinsic_matrices)[0].cpu().numpy()
        y,x=np.mgrid[:36,:64]
        rays=np.stack([np.ones_like(x),-(x+.5-k[0,2])/k[0,0],-(y+.5-k[1,2])/k[1,1]],axis=-1).reshape(-1,3)
        self.rays=(rays/np.linalg.norm(rays,axis=1,keepdims=True)).astype(np.float32)
        self.distance=wp.full(64*36,float('inf'),dtype=wp.float32,device=self.device)
        self.hits=wp.empty(64*36,dtype=wp.vec3,device=self.device)
        self.normals=wp.empty(64*36,dtype=wp.vec3,device=self.device)
        self.face=wp.empty(64*36,dtype=wp.int32,device=self.device)
        self.mesh=wp.empty(64*36,dtype=wp.int16,device=self.device)
        path=ROOT/'.deps/InstinctLab/source/instinctlab/instinctlab/utils/warp/kernels.py'
        Path(output).write_text(json.dumps({'scope':'Simulated camera only; no mesh metadata or transforms passed to actor',
            'kernel':str(path.relative_to(ROOT)),'sha256':hashlib.sha256(path.read_bytes()).hexdigest(),
            'min_ray_distance_m':.1,'max_optical_distance_m':1e6,'included':included,'excluded':excluded,
            'rays':'Official pinhole +0.5 pixel centres, x forward/y left/z up, normalized',
            'intrinsic_matrix':k.tolist(),'camera_geometry':'Actual Newton visible mesh vertices/scales and live transforms; exact box triangulation'},indent=2)+'\n')

    def capture(self):
        data=self.camera.data  # Updates renderer geometry/poses through the actual camera sensor.
        body=self.backend.state_0.body_q.numpy()
        local=self.locals[self.indices];owners=self.owners[self.indices]
        rlocal=Rotation.from_quat(local[:,3:]);rotation=rlocal.as_quat();position=local[:,:3].copy()
        dynamic=owners>=0
        if dynamic.any():
            parent=body[owners[dynamic]];rparent=Rotation.from_quat(parent[:,3:])
            rotation[dynamic]=(rparent*rlocal[dynamic]).as_quat()
            position[dynamic]=parent[:,:3]+rparent.apply(local[dynamic,:3])
        r=Rotation.from_quat(rotation);inverse=r.inv()
        transforms=np.c_[position,rotation].astype(np.float32)
        invtransforms=np.c_[inverse.apply(-position),inverse.as_quat()].astype(np.float32)
        cp=self.tensor(data.pos_w)[0].cpu().numpy();cq=self.tensor(data.quat_w_world)[0].cpu().numpy()
        directions=Rotation.from_quat(cq).apply(self.rays).astype(np.float32)
        starts=np.tile(cp,(len(directions),1)).astype(np.float32)
        self.distance.fill_(float('inf'))
        wp.launch(self.kernel,len(directions),[self.ids,
            wp.array(transforms,dtype=wp.transform,device=self.device),wp.array(invtransforms,dtype=wp.transform,device=self.device),
            self.groups,self.group_indices,self.slices,wp.array(starts,dtype=wp.vec3,device=self.device),
            wp.array(directions,dtype=wp.vec3,device=self.device),self.hits,self.distance,self.normals,self.face,self.mesh,
            2e6,.1,1,0,0,0],device=self.device)
        depth=self.distance.numpy()*self.rays[:,0]
        # Original grouped camera converts misses to max after forward-depth projection.
        depth=np.minimum(depth,1e6).reshape(36,64).astype(np.float32)
        if not np.isfinite(depth).all():raise ValueError('Official sensor failed to produce finite clipped optical depth')
        return depth
