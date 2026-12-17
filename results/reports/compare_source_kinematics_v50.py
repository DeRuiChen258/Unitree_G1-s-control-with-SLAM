import glob,json,numpy as np,mujoco as mj
from visual_runtime.project_paths import original_robot_model
for name in ['whole_body_control_stairs_reference_seed42_v1','*source_course*v34','*source_course*v47']:
 f=glob.glob('results/runs/'+name)[0]; m=mj.MjModel.from_xml_path(str(original_robot_model()));d=mj.MjData(m);qi=m.jnt_qposadr[m.actuator_trnid[:,0]]
 assert json.load(open(f+'/physics_schema.json'))['joint_names']==[m.joint(int(j)).name for j in m.actuator_trnid[:,0]]
 print(name)
 for l in open(f+'/physics.jsonl'):
  p=json.loads(l);t=p['timestamp'];i=round((t-20.8)/1.6)
  if i<0 or i>8 or abs(t-20.8-1.6*i)>.001:continue
  d.qpos[:3]=p['root_position_world'];d.qpos[3:7]=p['root_quaternion_wxyz'];d.qpos[qi]=p['joint_position'];mj.mj_kinematics(m,d)
  ps=[]
  for side in ['right','left']:
   id=m.body(side+'_ankle_roll_link').id;pos=d.xpos[id]+d.xmat[id].reshape(3,3)@np.array([.035,0,-.035])
   ps.append(pos)
  s=1 if i%2 else -1
  print(round(t,1),'foot err',np.rint((ps[i%2]-[4.15+.3*i,.085*s,1.35-.15*i])*1000).astype(int),'pelvis-foot',np.rint((d.qpos[:3]-ps[i%2])*1000).astype(int),'knees',np.round(d.qpos[qi][[3,9]],2))
