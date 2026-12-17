#include "visual/behavior.hpp"
#include <pybind11/eigen.h>
#include <pybind11/pybind11.h>
namespace py=pybind11;using namespace visual;
PYBIND11_MODULE(visual_behavior,m){
    auto motion=py::class_<MotionFeedback>(m,"MotionFeedback").def(py::init<>());
#define MOTION_FIELD(name) motion.def_readwrite(#name,&MotionFeedback::name)
    MOTION_FIELD(now);MOTION_FIELD(vision_age);MOTION_FIELD(speed);MOTION_FIELD(heading_error);MOTION_FIELD(tilt);MOTION_FIELD(goal_distance);
    MOTION_FIELD(tracking);MOTION_FIELD(flat_clear);MOTION_FIELD(terrain_clear);MOTION_FIELD(depth_ready);MOTION_FIELD(double_support);
#undef MOTION_FIELD
    py::class_<MotionSelection>(m,"MotionSelection").def_readonly("state",&MotionSelection::state).def_readonly("reason",&MotionSelection::reason)
      .def_readonly("fast_weight",&MotionSelection::fast_weight).def_readonly("fast_target",&MotionSelection::fast_target)
      .def_readonly("hiking_target",&MotionSelection::hiking_target).def_readonly("safe_stop",&MotionSelection::safe_stop);
    py::class_<VisualMotionSelector>(m,"VisualMotionSelector").def(py::init<double,double,double,double>(),py::arg("fast_speed")=1.1,py::arg("hiking_speed")=.25,py::arg("transition")=.4,py::arg("dwell")=.35)
      .def("update",&VisualMotionSelector::update);
    auto f=py::class_<BehaviorFeedback>(m,"Feedback").def(py::init<>());
#define FIELD(name) f.def_readwrite(#name,&BehaviorFeedback::name)
    FIELD(now);FIELD(vision_age);FIELD(speed);FIELD(heading_error);FIELD(support_delta);FIELD(tilt);
    FIELD(tracking);FIELD(stance);FIELD(gait_ready);FIELD(gait_failed);FIELD(solver_ok);FIELD(cancel);
    FIELD(goal_visible);FIELD(target_visible);FIELD(target_held);FIELD(grasp_verified);FIELD(placed_verified);
    FIELD(path_valid);FIELD(obstacle_blocked);FIELD(position);FIELD(goal);FIELD(target);
#undef FIELD
    py::class_<BehaviorDecision>(m,"Decision").def_readonly("state",&BehaviorDecision::state).def_readonly("reason",&BehaviorDecision::reason)
      .def_readonly("allow_step",&BehaviorDecision::allow_step).def_readonly("has_goal",&BehaviorDecision::has_goal)
      .def_readonly("complete",&BehaviorDecision::complete).def_readonly("safe_stop",&BehaviorDecision::safe_stop).def_readonly("goal",&BehaviorDecision::goal);
    py::class_<BehaviorPlanner>(m,"Planner").def(py::init<>()).def("start",&BehaviorPlanner::start).def("update",&BehaviorPlanner::update);
}
