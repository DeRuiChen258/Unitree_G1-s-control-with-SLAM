"""Compare the generated Newton USD to the source URDF by joint name."""
from pathlib import Path
import json
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import newton
import numpy as np
from simulation.inspire_hands import hand_urdf

source=Path(hand_urdf('right').find('mujoco/compiler').get('meshdir'))
original=newton.ModelBuilder()
original.add_urdf(str(source/'g1_29dof_rev_1_0_with_inspire_hand_FTP.urdf'),floating=True,collapse_fixed_joints=True)
usd=newton.ModelBuilder()
usd.add_usd('assets/generated/inspire/g1_ftp.usdc',collapse_fixed_joints=True)
config=json.loads(Path('configs/inspire_joint_map.json').read_text())
names=config['body_joint_order']+config['hand_actuators']+list(config['mimic'])
def index(b):
    return {s.split('/')[-1]:i for i,s in enumerate(b.joint_label) if i}
assert set(names)==set(index(usd))==set(index(original))
assert usd.joint_count==54 and len(usd.constraint_mimic_joint0)==12
for k,follower in enumerate(usd.constraint_mimic_joint0):
    rule=config['mimic'][usd.joint_label[follower].split('/')[-1]]
    assert usd.constraint_mimic_joint1[k]==index(usd)[rule['joint']]
    assert np.isclose(usd.constraint_mimic_coef1[k],float(rule['multiplier']))
    assert np.isclose(usd.constraint_mimic_coef0[k],float(rule.get('offset',0)))
models=[b.finalize(device='cuda:0') for b in (original,usd)]
poses=[]
for b,m in zip((original,usd),models):
    q=m.joint_q.numpy().copy()
    for k,name in enumerate(names):
        q[b.joint_q_start[index(b)[name]]]=.1*np.sin(k+1)
    m.joint_q.assign(q)
    state=m.state()
    newton.eval_fk(m,m.joint_q,m.joint_qd,state)
    pos=state.body_q.numpy()
    poses.append(np.array([pos[b.joint_child[index(b)[name]]] for name in names]))
a,b=poses
errors=np.linalg.norm(a[:,:3]-b[:,:3],axis=1)
angles=2*np.arccos(np.clip(abs((a[:,3:]*b[:,3:]).sum(1)),0,1))
result=dict(joints=len(names),mimics=len(usd.constraint_mimic_joint0),shapes=len(usd.shape_body),
            peak_position_m=float(errors.max()),peak_rotation_rad=float(angles.max()),
            worst=names[errors.argmax()],dof=models[1].joint_dof_count)
print(result)
Path('results/reports/inspire_usd.json').write_text(json.dumps(result,indent=2))
assert result['peak_position_m']<1e-5 and result['peak_rotation_rad']<.002
