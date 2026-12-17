"""Independent post-exit audit of original cadence and repeated descent references."""
import json,sys,numpy as np
from pathlib import Path
for v in sys.argv[1:]:
    R=Path('results/reports')
    run=Path(f'results/runs/entry_pair_source_course_seed702_v{v}')
    profile=json.loads((run/'source_case_profile.json').read_text())
    plans=json.load(open(run/'planning.json'))
    assert profile['entry_only']
    assert not any(p.get('component')=='visual_dynamic_landing_bias' for p in plans)
    goals={p['source_event_index']:p for p in plans if p.get('accepted') and 'own_cad_foot_reference' in p}
    descent=[i for i,d in goals.items() if (d.get('observed_tread') or {}).get('source_descending_transition')]
    cfg=profile['source_gait_config']['alternating_stairs']
    repeated=[]
    if len(descent)>=2:
        a,b=descent[:2];anchor=goals[b];R0=np.array(anchor['case_to_odom_rotation']);origin=np.array(anchor['case_to_odom_origin'])
        position=lambda p:(np.asarray(p['own_cad_foot_reference'])-origin)@R0
        drop=goals[a]['observed_tread']['observed_height_case_m']-anchor['observed_tread']['observed_height_case_m']
        for i in descent[2:]:
            p=goals[i];assert p['source']=='ORIGINAL_CASE_REPEAT_FROM_SECOND_TREAD'
            assert p['side']==i%2 and not any(q.get('component')=='original_case_visual_position_update' and q['source_event_index']==i for q in plans)
            assert p['landing_position_compensation']['applied_forward_m']==p['landing_position_compensation']['lateral_reference_bias_m']==0.
            expected=position(anchor)+np.array([.30,0.,-drop])*(i-b)
            expected[1]=cfg['half_width_m']*(-1)**i
            np.testing.assert_allclose(position(p),expected,rtol=0,atol=1e-10)
            assert abs(p['source_event_start_s']-anchor['source_event_start_s']-(i-b)*cfg['descent_step_time_s'])<1e-9
            repeated.append(dict(event=i,goal=position(p).tolist(),start_s=p['source_event_start_s']))
    print('version',v,'descending events',descent,'repeated',len(repeated))
    (R/f'entry_repeat_v{v}.json').write_text(json.dumps(dict(scope=__doc__,descent_events=descent,repeated=repeated,physical_success=False),indent=2))
