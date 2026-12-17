"""Verify the reviewed ideal-renderer contract, without reading scene geometry."""
import hashlib
import importlib.util
import json
from pathlib import Path


def verify_newton_depth_contract():
    config=json.loads((Path(__file__).resolve().parents[1]/'configs/newton_depth_contract.json').read_text())
    for source in config['sources']:
        spec=importlib.util.find_spec(source['package'])
        if spec is None or spec.origin is None:raise RuntimeError('Depth contract package unavailable')
        path=Path(spec.origin).parent/source['relative']
        if hashlib.sha256(path.read_bytes()).hexdigest()!=source['sha256']:
            raise RuntimeError('Unreviewed renderer depth semantics: '+str(path))
    return config['id']
