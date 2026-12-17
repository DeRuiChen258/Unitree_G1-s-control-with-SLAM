"""Run every unit case in separate framework groups; normal Python shutdown."""
import argparse,faulthandler,json,sys,unittest
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('group',choices=['vision_control','warp']);a=p.parse_args()
faulthandler.enable();faulthandler.dump_traceback_later(40,repeat=True)
root=Path.cwd();sys.path.insert(0,str(root/'tests'));sys.path.insert(0,str(root))
modules=[f.stem for f in sorted((root/'tests').glob('test_*.py')) if (f.stem=='test_hiking_official_depth')==(a.group=='warp')]
suite=unittest.defaultTestLoader.loadTestsFromNames(modules)
result=unittest.TextTestRunner(verbosity=1).run(suite)
report={'scope':__doc__,'group':a.group,'modules':modules,'tests':result.testsRun,'skipped':len(result.skipped),
 'failures':[(str(t),s) for t,s in result.failures],'errors':[(str(t),s) for t,s in result.errors],
 'assertions_pass':result.wasSuccessful(),'process_exit_must_be_verified_separately':True}
out=root/f'results/reports/unit_group_{a.group}_v55.json'
if out.exists():raise FileExistsError(out)
out.write_text(json.dumps(report,indent=2)+'\n');print('TEST_BODY_FINISHED',a.group,result.testsRun,flush=True)
sys.exit(0 if result.wasSuccessful() else 1)
