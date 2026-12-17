"""Offline feasibility probes for saved own-model WBC constraints. Never imported online."""
import argparse
import hashlib
import json
from pathlib import Path
import numpy as np
from scipy.optimize import linprog


def diagnose(path):
    path=Path(path)
    with np.load(path,allow_pickle=False) as data:
        A=data['constraints'];lo=data['lower'];hi=data['upper'];groups=data['row_groups'].astype(str)
    if A.ndim!=2 or lo.shape!=(len(A),) or hi.shape!=lo.shape or groups.shape!=lo.shape or not np.isfinite(A).all():
        raise ValueError('Saved QP dimensions/finite coefficients')
    # Directly expose conflicting bounds on the same acceleration coordinate.
    coordinate_rows={};conflicts=[]
    for i,row in enumerate(A):
        nz=np.flatnonzero(abs(row)>1e-12)
        if len(nz)!=1:continue
        j=int(nz[0]);a=float(row[j]);lower,upper=(float(lo[i]/a),float(hi[i]/a)) if a>0 else (float(hi[i]/a),float(lo[i]/a))
        coordinate_rows.setdefault(j,[]).append((lower,upper,i))
    for j,rows in coordinate_rows.items():
        lower=max(rows,key=lambda x:x[0]);upper=min(rows,key=lambda x:x[1])
        if lower[0]>upper[1]+1e-8:
            conflicts.append({'acceleration_coordinate':j,'lower':lower[0],'upper':upper[1],
                'lower_row':lower[2],'lower_group':str(groups[lower[2]]),'upper_row':upper[2],'upper_group':str(groups[upper[2]])})
    probes=[]
    for drop in [None,*dict.fromkeys(groups.tolist())]:
        mask=np.ones(len(lo),bool) if drop is None else groups!=drop
        equal=mask&(lo==hi);u=mask&~equal&(hi<1e19);l=mask&~equal&(lo>-1e19)
        result=linprog(np.zeros(A.shape[1]),A_ub=np.r_[A[u],-A[l]],b_ub=np.r_[hi[u],-lo[l]],
            A_eq=A[equal] if equal.any() else None,b_eq=lo[equal] if equal.any() else None,
            bounds=[(None,None)]*A.shape[1],method='highs')
        probes.append({'removed_group':drop,'status':int(result.status),'message':result.message})
    return {'scope':'Offline mathematical feasibility only. Group-removal probes do not modify online constraints, commands or original trial outcomes.',
        'problem':str(path.resolve()),'problem_sha256':hashlib.sha256(path.read_bytes()).hexdigest(),
        'constraint_rows':len(lo),'variables':A.shape[1],'coordinate_bound_conflicts':conflicts,'group_removal_probes':probes}


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('problem',type=Path);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    result=diagnose(a.problem);a.output.parent.mkdir(parents=True,exist_ok=True);a.output.write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2))
