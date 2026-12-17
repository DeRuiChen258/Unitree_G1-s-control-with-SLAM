"""Explicit simulation setup contract for native MuJoCo joint-stop response.

Changes solver model parameters before the first step, never state or forces.
"""
import json
from pathlib import Path
import numpy as np


def apply_mujoco_reference_stops(robot, output):
    import newton
    from isaaclab_newton.physics.newton_manager import NewtonManager
    manager=NewtonManager;model=manager.get_model();solver=manager._solver
    attrs=getattr(model,"mujoco",None)
    if attrs is None or not hasattr(attrs,"solreflimit") or not hasattr(attrs,"solreflimit_mode"):
        raise RuntimeError("Newton raw joint-limit solref contract unavailable")
    raw=attrs.solreflimit.numpy().copy();mode=attrs.solreflimit_mode.numpy().copy()
    starts=model.joint_qd_start.numpy();mapping=solver.mjc_jnt_to_newton_dof.numpy()[0]
    selected=[];joints=[]
    for name in robot.joint_names:
        matches=[i for i,label in enumerate(model.joint_label) if label.rsplit('/',1)[-1]==name]
        if len(matches)!=1:raise ValueError("Joint-stop robot name mapping: "+name)
        dof=int(starts[matches[0]]);matches=np.flatnonzero(mapping==dof)
        if len(matches)!=1:raise ValueError("Joint-stop MuJoCo mapping: "+name)
        selected.append(dof);joints.append(int(matches[0]))
    before=solver.mjw_model.jnt_solref.numpy()[0,joints].copy()
    raw[selected]=[.02,1.];mode[selected]=1 # Newton SOLREF_MODE_RAW
    attrs.solreflimit.assign(raw);attrs.solreflimit_mode.assign(mode)
    solver.notify_model_changed(newton.ModelFlags.JOINT_DOF_PROPERTIES)
    after=solver.mjw_model.jnt_solref.numpy()[0,joints].copy()
    if not np.allclose(after,[.02,1.],rtol=0,atol=1e-6):raise RuntimeError("Joint-stop solref update not applied")
    report=dict(scope="Simulation constraint parameter comparison; no position, velocity, actuator limit, collider, mass or external-force mutation",
                reference_repository="https://github.com/jie0110/hiking-in-the-wild-sim2sim",
                reference_commit="557d07479d76a6a077b142636fba9d1de58c7e06",
                reference="MuJoCo implicit solreflimit defaults (0.02, 1.0) in reference robot XML",
                joint_names=list(robot.joint_names),newton_dofs=selected,mujoco_joints=joints,
                before_solref=before.tolist(),after_solref=after.tolist(),mode="raw_mujoco_solref",
                real_hardware_validation=False)
    Path(output).write_text(json.dumps(report,indent=2));return report
