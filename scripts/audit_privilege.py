"""Static candidate audit, not a proof that a future integrated controller is safe."""
import argparse
import ast
import hashlib
import json
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[1]
FORBIDDEN = {"root_pos_w", "root_pose_w", "root_lin_vel_w", "body_pos_w", "body_quat_w",
             "ray_hits_w", "qpos", "xpos", "get_current_stage", "GetPrimAtPath",
             "write_root_pose_to_sim", "write_root_pose_to_sim_index", "set_world_poses"}


def scan_python(path):
    tree = ast.parse(path.read_text())
    return [{"line": n.lineno, "symbol": n.attr} for n in ast.walk(tree)
            if isinstance(n, ast.Attribute) and n.attr in FORBIDDEN]


def audit_sources(root,review_path=None):
    root=Path(root);review_path=Path(review_path) if review_path else root/'configs/private_model_access_review.json'
    review=json.loads(review_path.read_text()) if review_path.is_file() else {}
    hits = []
    for d in ["python", "src", "runtime", "bindings", "cuda"]:
        for f in sorted((root / d).rglob("*")):
            if f.suffix == ".py":
                candidates = scan_python(f)
            elif f.suffix in {".cpp", ".c", ".cu", ".hpp", ".h"}:
                candidates = [{"line": i, "symbol": symbol} for i, line in enumerate(f.read_text().splitlines(), 1)
                              for symbol in sorted(FORBIDDEN) if re.search(r"\b" + re.escape(symbol) + r"\b", line)]
            else:
                continue
            hits.extend({"file": str(f.relative_to(root)), **c} for c in candidates)
    accepted=[];remaining=[];hashes={}
    for hit in hits:
        path=root/hit['file']
        if hit['file'] not in hashes:hashes[hit['file']]=hashlib.sha256(path.read_bytes()).hexdigest()
        source_matches=review.get('reviewed_source_sha256',{}).get(hit['file'])==hashes[hit['file']]
        line=path.read_text().splitlines()[hit['line']-1];line_sha=hashlib.sha256(line.encode()).hexdigest()
        record=next((r for r in review.get('accesses',[]) if all(r.get(k)==hit[k] for k in ['file','line','symbol'])
            and r.get('line_sha256')==line_sha),None)
        if source_matches and record and record.get('reason'):
            accepted.append({**hit,'reason':record['reason'],'reviewed_source_sha256':hashes[hit['file']]})
        else:remaining.append(hit)
    return {"scope": "Static online-source candidate scan with hash-pinned review of private own-model FK/IK buffers; diagnostic scripts/tests excluded",
              "status": "PASS" if not remaining else "FAIL", "findings": remaining,
              "raw_symbol_scan_status":"FAIL" if hits else "PASS","raw_symbol_findings":hits,
              "reviewed_private_model_access":accepted,"review_file":str(review_path),
              "limitation": "A qualified static review, not proof of runtime isolation or mission success. Observation injection, runtime provenance and causal episode audits remain separate requirements."}


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--output", type=Path, default=ROOT / "results/audit/privilege.json")
    a = p.parse_args();report=audit_sources(ROOT)
    a.output.parent.mkdir(parents=True, exist_ok=True)
    a.output.write_text(json.dumps(report, indent=2))
    print(json.dumps(report))
    raise SystemExit(report['status']!='PASS')


if __name__ == "__main__":
    main()
