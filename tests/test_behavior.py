import unittest
import numpy as np
import visual_behavior as b


class BehaviorTests(unittest.TestCase):
    def feedback(self):
        f=b.Feedback();f.tracking=True;f.vision_age=.01;f.stance=True;f.gait_ready=True;return f

    def test_semantic_goal_completion_requires_observation_and_stability(self):
        p=b.Planner();p.start("reach_green");f=self.feedback()
        self.assertEqual(p.update(f).state,"EXPLORE")
        f.goal_visible=True;f.goal=np.array([.6,0,.8]);f.speed=.2;f.now=.1
        self.assertFalse(p.update(f).complete)
        f.speed=0.;f.now=.2;self.assertFalse(p.update(f).complete)
        f.now=.6;self.assertTrue(p.update(f).complete)
        f.now=.8;self.assertTrue(p.update(f).complete)

    def test_visual_loss_holds_then_latches_without_reusing_path(self):
        p=b.Planner();p.start("reach_green");f=self.feedback();self.assertTrue(p.update(f).allow_step)
        f.now=.1;f.tracking=False;d=p.update(f);self.assertEqual(d.state,"LOCALIZE");self.assertFalse(d.allow_step)
        f.now=2.2;self.assertTrue(p.update(f).safe_stop)
        f.now=2.3;f.tracking=True;self.assertTrue(p.update(f).safe_stop)

    def test_observed_terrain_and_turning_drive_distinct_states(self):
        p=b.Planner();p.start("reach_green");f=self.feedback();f.goal_visible=True;f.goal=np.array([2.,0,.8]);f.path_valid=True
        for i,(height,heading,state) in enumerate([(.15,0,"CLIMB_STAIRS"),(-.15,0,"DESCEND_STAIRS"),(.03,0,"TRAVERSE_TERRAIN"),(0,.3,"TURN")]):
            f.now=i*.1;f.support_delta=height;f.heading_error=heading;d=p.update(f)
            self.assertEqual(d.state,state);self.assertTrue(d.allow_step)

    def test_unheld_object_never_triggers_place_in_approach_band(self):
        p=b.Planner();p.start("pick_red");f=self.feedback()
        f.target_visible=True;f.path_valid=True;f.target=np.array([.73,0.,.55])
        d=p.update(f)
        self.assertEqual(d.state,"APPROACH_TARGET")
        self.assertTrue(d.allow_step)
        self.assertFalse(d.complete)

    def test_no_semantic_detection_cannot_verify_grasp(self):
        p=b.Planner();p.start("pick_red");f=self.feedback();self.assertEqual(p.update(f).state,"SEARCH_TARGET")
        f.target_visible=True;f.target=np.array([.4,0,.5]);f.now=.1;self.assertEqual(p.update(f).state,"GRASP")
        f.target_held=True;f.now=.2;self.assertFalse(p.update(f).complete)
        f.grasp_verified=True;f.now=.3;self.assertTrue(p.update(f).complete)


if __name__=="__main__":unittest.main()
