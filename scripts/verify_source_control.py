"""Verify the user's original motion/control sources without modifying them."""
import argparse
import ast
import hashlib
import json
from pathlib import Path
from visual_runtime.wbc_source_reference import source_components

ROOT=Path(__file__).resolve().parents[1]


def digest(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def verify():
    lock=json.loads((ROOT/'configs/original_case_gait_lock.json').read_text())
    for name,sha in lock['native_motion_files_sha256'].items():
        if digest(ROOT/name)!=sha:raise ValueError('Native motion source changed: '+name)
    cls,cfg,_=source_components()
    if cfg['alternating_stairs']!=lock['case_gait_config']:raise ValueError('Original source control configuration changed')
    directory=Path(cls.plan.__code__.co_filename).parent
    tree=ast.parse((ROOT/lock['case_source']).read_text())
    for name,sha in lock['case_functions_ast_sha256'].items():
        node=next(n for n in ast.walk(tree) if isinstance(n,ast.FunctionDef) and n.name==name)
        if hashlib.sha256(ast.dump(node,include_attributes=False).encode()).hexdigest()!=sha:raise ValueError('Source action function changed: '+name)
    for qualified,sha in lock['case_execution_functions_ast_sha256'].items():
        file,name=qualified.split(':');parts=name.split('.');tree=ast.parse((directory/file).read_text())
        node=next(n for n in ast.walk(tree) if isinstance(n,ast.ClassDef if len(parts)>1 else ast.FunctionDef) and n.name==parts[0])
        if len(parts)>1:node=next(n for n in node.body if isinstance(n,ast.FunctionDef) and n.name==parts[1])
        if hashlib.sha256(ast.dump(node,include_attributes=False).encode()).hexdigest()!=sha:raise ValueError('Source execution function changed: '+qualified)
    sources={}
    for name in ['whole_body_control_source','mpc_source_control','g1_run_source','g1_turning_walk_source']:
        manifest=json.loads((ROOT/('configs/'+name+'.json')).read_text());source=Path(manifest['source_root'])
        files=manifest.get('files_sha256',manifest.get('sha256',{}))
        for file,sha in files.items():
            if digest(source/file)!=sha:raise ValueError('Original read-only project changed: '+str(source/file))
        sources[name]={'root':str(source),'verified_files':len(files)}
    return {'status':'PASS','native_motion_files_unchanged':len(lock['native_motion_files_sha256']),
        'original_action_function_asts_unchanged':len(lock['case_functions_ast_sha256']),
        'original_execution_function_asts_unchanged':len(lock['case_execution_functions_ast_sha256']),
        'original_control_configuration_preserved':True,
        'joint_limit_constraint_enabled':bool(cfg['alternating_stairs'].get('joint_limit_constraint',False)),
        'original_sources':sources,'scope':'Source/math/config equivalence; not a physical success claim'}


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    if a.output.exists():p.error('New audit output required')
    report=verify();a.output.write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report,indent=2))
