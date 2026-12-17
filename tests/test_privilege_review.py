import hashlib
import json
from pathlib import Path
import tempfile
import unittest
from scripts.audit_privilege import audit_sources


class PrivilegeReviewTests(unittest.TestCase):
    def test_private_review_is_hash_pinned_and_cannot_hide_scene_state_access(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);(root/'src').mkdir();(root/'python').mkdir();(root/'configs').mkdir()
            path=root/'src/control.cpp';line='data_->qpos[0] = estimated_position[0];';path.write_text(line+'\n')
            self.assertEqual(audit_sources(root)['status'],'FAIL')
            review=dict(reviewed_source_sha256={'src/control.cpp':hashlib.sha256(path.read_bytes()).hexdigest()},
                accesses=[dict(file='src/control.cpp',line=1,symbol='qpos',line_sha256=hashlib.sha256(line.encode()).hexdigest(),reason='Test private kinematics buffer')])
            (root/'configs/private_model_access_review.json').write_text(json.dumps(review))
            accepted=audit_sources(root);self.assertEqual(accepted['status'],'PASS');self.assertEqual(len(accepted['raw_symbol_findings']),1)
            actor=root/'python/actor.py';actor.write_text('position = robot.data.root_pos_w\n')
            rejected=audit_sources(root);self.assertEqual(rejected['status'],'FAIL');self.assertEqual(rejected['findings'][0]['symbol'],'root_pos_w')
            actor.unlink();path.write_text(line+'\n// source changed; requires a new review\n')
            self.assertEqual(audit_sources(root)['status'],'FAIL')


if __name__=='__main__':unittest.main()
