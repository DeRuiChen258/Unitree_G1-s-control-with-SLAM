import ast
import copy
from pathlib import Path
from types import SimpleNamespace
import unittest
import mujoco as mj
import numpy as np
import visual_control as native
from visual_runtime.wbc_source_reference import ROOT,source_components,source_posture
from visual_runtime.original_case_executor import OriginalCaseExecutor
from visual_runtime.original_case_sequence import original_event_schedule,OriginalCaseStairSequence
from test_observed_treads import observed_course


class OriginalCaseSequenceTests(unittest.TestCase):
    def test_missing_next_terrain_expires_at_original_cadence_without_extra_hold(self):
        model=native.RigidModel(str(ROOT/'assets/generated/g1_cad_dynamics.xml'));q=source_posture(model.names)
        model.update(np.array([0.,0.,.77]),np.array([1.,0,0,0]),np.zeros(3),np.zeros(3),q,np.zeros(29));state=model.state()
        terrain,_,_=observed_course();task=OriginalCaseStairSequence(.005,model.names,None)
        raw=np.ones(2,np.int32);loads=np.ones(2)*160.
        task.update(state,model,raw,loads,terrain,1.1,True,np.array([1.,0.]),2.,state.feet)
        epoch=task.gait.epoch;engine=task.gait.engine;deadline=engine.end_time-1.5
        with self.assertRaisesRegex(RuntimeError,'Next terrain was not observed'):
            task.update(state,model,raw,loads,terrain,epoch+deadline+.005,False,np.array([1.,0.]),2.,state.feet)
        self.assertEqual(task.gait.epoch,epoch);self.assertIs(task.gait.engine,engine)

    def test_new_visual_goals_keep_the_original_preview_initial_state(self):
        model=native.RigidModel(str(ROOT/'assets/generated/g1_cad_dynamics.xml'));q=source_posture(model.names)
        model.update(np.array([0.,0.,.77]),np.array([1.,0,0,0]),np.zeros(3),np.zeros(3),q,np.zeros(29));initial=model.state()
        terrain,_,_=observed_course();task=OriginalCaseStairSequence(.005,model.names,None)
        raw=np.ones(2,np.int32);loads=np.ones(2)*160.
        task.update(initial,model,raw,loads,terrain,1.1,True,np.array([1.,0.]),2.,initial.feet)
        fixed=copy.deepcopy(task.preview_initial_state);epoch=task.gait.epoch;engine=task.gait.engine
        model.update(np.array([.2,0.,.77]),np.array([1.,0,0,0]),np.array([.35,.1,0.]),np.zeros(3),q,np.zeros(29));current=model.state()
        task.update(current,model,raw,loads,terrain,epoch+3.,False,np.array([1.,0.]),2.,current.feet)
        next_goal=np.array([1.36,-.085,.296]);task._publish([(next_goal,{'accepted':True})],epoch+3.,current)
        oracle=task.gait.cls.__new__(task.gait.cls);oracle.__dict__=copy.deepcopy(engine.__dict__)
        oracle.preview=None;oracle.build_preview(fixed)
        for expected,actual in zip(oracle.preview,engine.preview):np.testing.assert_allclose(actual,expected,atol=1e-12)
        np.testing.assert_array_equal(task.preview_initial_state.com,fixed.com)
        np.testing.assert_array_equal(task.preview_initial_state.vel,fixed.vel)
        self.assertIs(task.gait.engine,engine);self.assertEqual(task.gait.epoch,epoch);self.assertAlmostEqual(engine.clock,3.)

    def test_event_times_match_the_full_unchanged_original_constructor(self):
        cls,config,_=source_components();cfg=config['alternating_stairs']
        model=native.RigidModel(str(ROOT/'assets/generated/g1_cad_dynamics.xml'))
        executor=OriginalCaseExecutor(model.names,model.motor_limits(),.005)
        robot=copy.copy(executor.robot)
        robot.sections=[(f'stairs_{i}',x-.15,x+.15) for i,x in enumerate([.9,1.2,1.5,1.8])]
        def height(x,y):return (0. if x<.7 or x>1.65 else .15 if x<1.05 or x>1.35 else .3),None
        robot.surface=SimpleNamespace(sample=height)
        source=Path(cls.plan.__code__.co_filename)
        tree=ast.parse(source.read_text());node=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='AlternatingStairs')
        namespace=dict(cls.plan.__globals__,mj=mj,InverseDynamics=executor.solver_class,SOLE=np.array([.035,0.,-.035]))
        exec(compile(ast.Module(body=[node],type_ignores=[]),str(source),'exec'),namespace)
        policy=SimpleNamespace(core=SimpleNamespace(default_qpos_mj=source_posture(model.names)))
        oracle=namespace['AlternatingStairs'](robot,policy,0.,None,None)
        goals=[event[3].copy() for event in oracle.events[:6]]
        actual=original_event_schedule(goals,cfg)
        for result,expected in zip(actual.events,oracle.events):
            np.testing.assert_allclose(result[:3],expected[:3],atol=1e-12)
            np.testing.assert_allclose(result[3],expected[3],atol=1e-12)
        self.assertAlmostEqual(actual.events[1][0]-actual.events[0][0],1.4)
        self.assertAlmostEqual(actual.events[-1][1]-actual.events[-1][0],1.6*.65)
        self.assertEqual(actual.descent_start_time,oracle.descent_start_time)

    def test_first_visual_stair_starts_one_continuous_clock_at_original_cadence(self):
        model=native.RigidModel(str(ROOT/'assets/generated/g1_cad_dynamics.xml'));q=source_posture(model.names)
        model.update(np.array([0.,0.,.77]),np.array([1.,0,0,0]),np.zeros(3),np.zeros(3),q,np.zeros(29))
        state=model.state();terrain,_,_=observed_course()
        task=OriginalCaseStairSequence(.005,model.names,None)
        raw=np.ones(2,np.int32);loads=np.ones(2)*160.
        ref,info=task.update(state,model,raw,loads,terrain,1.1,True,np.array([1.,0.]),2.,state.feet)
        self.assertTrue(task.started);self.assertTrue(info['first_stair_confirmed'])
        epoch=task.gait.epoch;engine=task.gait.engine;solver=engine.solver
        np.testing.assert_allclose([event[0] for event in engine.events[:3]],[1.5,2.9,4.3],atol=1e-12)
        # Continuing at nonzero measured velocity must not insert another settle
        # or require the former <.08m/s per-step restart condition.
        model.update(np.array([0.,0.,.77]),np.array([1.,0,0,0]),np.array([.2,0,0]),np.zeros(3),q,np.zeros(29))
        state=model.state()
        for local_time,event_index in [(1.6,0),(3.0,1),(4.4,2)]:
            _,info=task.update(state,model,raw,loads,terrain,epoch+local_time,False,np.array([1.,0.]),2.,state.feet)
            self.assertIs(task.gait.engine,engine);self.assertIs(task.gait.engine.solver,solver)
            self.assertEqual(task.gait.epoch,epoch);self.assertAlmostEqual(info['source_clock_s'],local_time)
            self.assertEqual(info['source_active_event_index'],event_index)
        self.assertEqual(task.gait.cfg,source_components()[1]['alternating_stairs'])

    def test_no_visual_first_stair_does_not_start_a_blind_sequence(self):
        model=native.RigidModel(str(ROOT/'assets/generated/g1_cad_dynamics.xml'));q=source_posture(model.names)
        model.update(np.array([0.,0.,.77]),np.array([1.,0,0,0]),np.zeros(3),np.zeros(3),q,np.zeros(29));state=model.state()
        terrain,_,_=observed_course(far_edge=False);task=OriginalCaseStairSequence(.005,model.names,None)
        ref,info=task.update(state,model,np.ones(2,np.int32),np.ones(2)*160.,terrain,1.1,True,np.array([1.,0.]),2.,state.feet)
        self.assertIsNone(ref);self.assertFalse(task.started);self.assertEqual(task.gait.engine.events,[])
