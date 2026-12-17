"""Geometric sole/support classification, independent of motion control.

A stair's upper edge may support a rolling sole with a diagonal normal. A
normal-angle test alone confuses this with striking its vertical riser.
"""
import itertools
import numpy as np
import mujoco as mj


class SoleSupportClassifier:
    version = 3

    def __init__(self, model):
        self.model = model
        self.vertices = {}
        for geom in range(model.ngeom):
            kind = int(model.geom_type[geom])
            if kind == int(mj.mjtGeom.mjGEOM_BOX):
                self.vertices[geom] = np.array(list(itertools.product([-1., 1.], repeat=3))) * model.geom_size[geom]
            elif kind == int(mj.mjtGeom.mjGEOM_MESH):
                mesh = int(model.geom_dataid[geom])
                start = int(model.mesh_vertadr[mesh]);count = int(model.mesh_vertnum[mesh])
                self.vertices[geom] = model.mesh_vert[start:start+count].copy()

    def classify(self, foot, world, point, normal_on_foot, positions, rotations, foot_up):
        m = self.model
        point = np.asarray(point)
        normal = np.asarray(normal_on_foot)
        R = np.asarray(rotations[foot]).reshape(3, 3)
        local = R.T @ (point - positions[foot])
        kind = int(m.geom_type[foot])
        if kind == int(mj.mjtGeom.mjGEOM_BOX):
            lower_feature = bool(local[2] <= -m.geom_size[foot, 2] + .001)
        elif kind == int(mj.mjtGeom.mjGEOM_SPHERE):
            lower_feature = bool(np.dot(point-positions[foot], foot_up) <= .001)
        else:
            lower_feature = False
        details = dict(policy_version=self.version, lower_sole_feature=lower_feature,
                       upward_normal_z=float(normal[2]), world_top_height_m=None)
        if not lower_feature or normal[2] <= 0.:
            return False, {**details, "reason": "side_or_upper_sole_or_downward_force"}
        if normal[2] >= .7:
            return True, {**details, "reason": "upward_sole_support"}
        # Restrict diagonal support to a real horizontal upper face/edge. A
        # contact lower down a vertical riser remains forbidden. These 2 mm
        # identify a surface feature; the separate 4 mm penetration limit is
        # unchanged and remains mandatory.
        if world not in self.vertices:
            return False, {**details, "reason": "unreviewed_diagonal_support_geometry"}
        vertices = self.vertices[world] @ np.asarray(rotations[world]).reshape(3, 3).T + positions[world]
        top = float(vertices[:, 2].max())
        upper = vertices[vertices[:, 2] >= top-1e-5]
        horizontal_face = len(upper) >= 3 and np.linalg.matrix_rank(upper[:, :2]-upper[:, :2].mean(0), tol=1e-7) == 2
        at_upper_edge = horizontal_face and abs(point[2]-top) <= .002
        return bool(at_upper_edge), {**details, "world_top_height_m": top,
                                    "reason": "sole_on_upper_edge" if at_upper_edge else "riser_below_upper_face"}
