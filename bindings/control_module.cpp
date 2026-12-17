#include "visual/control.hpp"
#include "visual/abi.h"
#include "visual/gait.hpp"
#include <pybind11/eigen.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
namespace py=pybind11;
using namespace visual;
class CommandGate {
    vg_gate gate_;Vec lo_,hi_;uint64_t sequence_=0;
public:
    CommandGate(const Vec& lo,const Vec& hi):lo_(lo),hi_(hi){vg_init(&gate_);}
    uint64_t arm(uint32_t owner,double now){sequence_=0;return vg_arm(&gate_,owner,now);}
    int check(const Vec& v,double timestamp,double now,double ttl){
        vg_command c{VISUAL_ABI_VERSION,gate_.owner,gate_.epoch,++sequence_,timestamp,timestamp+ttl,v.data(),std::size_t(v.size())};
        return vg_check(&gate_,&c,now,lo_.data(),hi_.data(),std::size_t(lo_.size()));
    }
    int watchdog(double now){return vg_watchdog(&gate_,now);}
};
PYBIND11_MODULE(visual_control,m){
    py::class_<JointReferenceGovernor>(m,"JointReferenceGovernor")
      .def(py::init<const Vec&,const Vec&,const Vec&,double>())
      .def("reset",&JointReferenceGovernor::reset).def("step",&JointReferenceGovernor::step).def("set_speed",&JointReferenceGovernor::set_speed);
    m.attr("dynamics_scope")="Own robot model filled from estimated base and encoders; not simulator state";
    py::class_<QpResult>(m,"QpResult")
      .def_readonly("x",&QpResult::x).def_readonly("status",&QpResult::status).def_readonly("code",&QpResult::code)
      .def_readonly("iterations",&QpResult::iterations).def_readonly("primal",&QpResult::primal).def_readonly("dual",&QpResult::dual)
      .def_readonly("objective",&QpResult::objective).def_readonly("wall_ms",&QpResult::wall_ms)
      .def_readonly("violation",&QpResult::violation).def_readonly("valid",&QpResult::valid);
    py::class_<DenseQp>(m,"DenseQp").def(py::init<>()).def("solve",&DenseQp::solve,
        py::arg("P"),py::arg("q"),py::arg("A"),py::arg("lower"),py::arg("upper"),
        py::arg("tolerance")=1e-5,py::arg("time_limit")=.02);
    py::class_<ActiveSetQp>(m,"ActiveSetQp").def(py::init<>()).def("solve",&ActiveSetQp::solve,
        py::arg("P"),py::arg("q"),py::arg("A"),py::arg("lower"),py::arg("upper"),
        py::arg("tolerance")=1e-6,py::arg("time_limit")=.02);
    py::class_<ModelState>(m,"ModelState").def_readonly("com",&ModelState::com).def_readonly("velocity",&ModelState::velocity)
      .def_readonly("torso",&ModelState::torso).def_readonly("feet",&ModelState::feet).def_readonly("foot_rotation",&ModelState::foot_rotation)
      .def_readonly("mass",&ModelState::mass);
    // Lowest point is derived from the robot's CAD sole, not terrain queries.
    py::class_<ContactKinematics>(m,"ContactKinematics").def_readonly("points",&ContactKinematics::points)
      .def_readonly("velocity",&ContactKinematics::velocity).def_readonly("modes",&ContactKinematics::modes).def_readonly("local_points",&ContactKinematics::local_points);
    py::class_<RigidModel>(m,"RigidModel").def(py::init<const std::string&>())
      .def_readonly("names",&RigidModel::names).def("update",&RigidModel::update).def("state",&RigidModel::state)
      .def("jacobian",&RigidModel::jacobian,py::arg("body"),py::arg("point"),py::arg("angular")=false)
      .def("mass_matrix",&RigidModel::mass_matrix).def("bias",&RigidModel::bias)
      .def("joint_positions",&RigidModel::joint_positions).def("joint_velocities",&RigidModel::joint_velocities)
      .def("limits",&RigidModel::limits).def("motor_limits",&RigidModel::motor_limits)
      .def("nv",&RigidModel::nv).def("nu",&RigidModel::nu).def("foot",&RigidModel::foot).def("torso",&RigidModel::torso)
      .def("body_id",&RigidModel::body_id).def("body_position",&RigidModel::body_position).def("rotation",&RigidModel::rotation)
      .def("com_jacobian",&RigidModel::com_jacobian).def("generalized_velocity",&RigidModel::generalized_velocity)
      .def("velocity_indices",&RigidModel::velocity_indices).def("self_collision_spheres",&RigidModel::self_collision_spheres)
      .def("self_geometry_boxes",&RigidModel::self_geometry_boxes)
      .def("angular_momentum",&RigidModel::angular_momentum)
      .def("contact_kinematics",&RigidModel::contact_kinematics,py::arg("world_base_rotation"),py::arg("support_masks")=Eigen::Vector2i::Zero())
      .def("sole_candidates",&RigidModel::sole_candidates,py::arg("side"),py::arg("up")=V3::UnitZ())
      .def("sole_force_points",&RigidModel::sole_force_points,py::arg("side"),py::arg("mask")=0)
      .def("foot_ik",&RigidModel::foot_ik)
      .def("stance_ik",&RigidModel::stance_ik)
      .def("self_separation",&RigidModel::self_separation,py::arg("clearance")=.015,py::arg("horizon")=.12,py::arg("broad_phase")=true);
    py::class_<FootIkResult>(m,"FootIkResult").def_readonly("valid",&FootIkResult::valid).def_readonly("joints",&FootIkResult::joints)
      .def_readonly("base_position",&FootIkResult::base_position)
      .def_readonly("torso",&FootIkResult::torso)
      .def_readonly("pelvis",&FootIkResult::pelvis)
      .def_readonly("position_error",&FootIkResult::position_error).def_readonly("rotation_error",&FootIkResult::rotation_error)
      .def_readonly("minimum_margin",&FootIkResult::minimum_margin).def_readonly("iterations",&FootIkResult::iterations);
    py::class_<CommandGate>(m,"CommandGate").def(py::init<const Vec&,const Vec&>())
      .def("arm",&CommandGate::arm).def("check",&CommandGate::check).def("watchdog",&CommandGate::watchdog);
    m.attr("model_input_contract")="estimated pose/velocity plus named joint encoders only";
    py::class_<Estimate>(m,"Estimate").def_readonly("position",&Estimate::position).def_readonly("velocity",&Estimate::velocity)
      .def_property_readonly("quaternion_wxyz",[](const Estimate& e){return Eigen::Vector4d(e.orientation.w(),e.orientation.x(),e.orientation.y(),e.orientation.z());})
      .def_readonly("covariance",&Estimate::covariance).def_readonly("timestamp",&Estimate::timestamp)
      .def_readonly("initialized",&Estimate::initialized);
    py::class_<StateEstimator>(m,"StateEstimator").def(py::init<>()).def("state",&StateEstimator::state)
      .def("initialize",&StateEstimator::initialize).def("propagate",&StateEstimator::propagate)
      .def("contact_update",&StateEstimator::contact_update).def("vision_update",&StateEstimator::vision_update)
      .def("reset_contact",&StateEstimator::reset_contact).def("shift_contact",&StateEstimator::shift_contact);
    py::class_<MpcResult>(m,"MpcResult").def_readonly("qp",&MpcResult::qp).def_readonly("position",&MpcResult::position)
      .def_readonly("velocity",&MpcResult::velocity).def_readonly("acceleration",&MpcResult::acceleration)
      .def_readonly("zmp",&MpcResult::zmp).def_readonly("next_position",&MpcResult::next_position)
      .def_readonly("next_velocity",&MpcResult::next_velocity).def_readonly("next_acceleration",&MpcResult::next_acceleration);
    py::class_<LipmMpc>(m,"LipmMpc").def(py::init<int,double>(),py::arg("horizon")=25,py::arg("dt")=.04)
      .def("solve",&LipmMpc::solve,py::arg("position"),py::arg("velocity"),py::arg("reference"),
        py::arg("support_lower"),py::arg("support_upper"),py::arg("height"),py::arg("support_faces")=Mat(0,3));
    m.def("support_polygon",&support_polygon);
    m.def("support_polygon_from_points",&support_polygon_from_points);
    py::class_<CentroidalResult>(m,"CentroidalResult").def_readonly("qp",&CentroidalResult::qp)
      .def_readonly("raw_solver_forces",&CentroidalResult::raw_solver_forces)
      .def_readonly("realized_contact_variables",&CentroidalResult::realized_contact_variables)
      .def_readonly("inactive_force_roundoff_N",&CentroidalResult::inactive_force_roundoff_N)
      .def_readonly("realized_constraint_violation",&CentroidalResult::realized_constraint_violation)
      .def_readonly("position",&CentroidalResult::position).def_readonly("velocity",&CentroidalResult::velocity)
      .def_readonly("momentum",&CentroidalResult::momentum).def_readonly("forces",&CentroidalResult::forces)
      .def_readonly("next_acceleration",&CentroidalResult::next_acceleration).def_readonly("contact_moments",&CentroidalResult::contact_moments).def_readonly("contact_point_forces",&CentroidalResult::contact_point_forces);
    py::class_<CentroidalMpc>(m,"CentroidalMpc").def(py::init<int,double>(),py::arg("horizon")=12,py::arg("dt")=.06)
      .def("solve",&CentroidalMpc::solve,py::arg("position"),py::arg("velocity"),py::arg("momentum_per_mass"),py::arg("mass"),
        py::arg("velocity_reference"),py::arg("ground_height"),py::arg("foot_positions"),py::arg("contacts"),py::arg("ground_height_plan")=Mat(0,2),py::arg("support_vertices")=std::vector<Mat>{},py::arg("state_reference")=Mat(0,6),py::arg("minimum_normal_force_plan")=Mat(0,2));
    py::class_<WbcResult>(m,"WbcResult").def_readonly("qp",&WbcResult::qp).def_readonly("torque",&WbcResult::torque)
      .def_readonly("force_positions",&WbcResult::force_positions)
      .def_readonly("contact_kinematic_rank",&WbcResult::contact_kinematic_rank)
      .def_readonly("centroidal_moment_weight_applied",&WbcResult::centroidal_moment_weight_applied)
      .def_readonly("velocity_damper_slack",&WbcResult::velocity_damper_slack)
      .def_readonly("acceleration",&WbcResult::acceleration).def_readonly("forces",&WbcResult::forces)
      .def_readonly("dynamics_residual",&WbcResult::dynamics_residual);
    py::class_<QpProblem,std::shared_ptr<QpProblem>>(m,"QpProblem")
      .def_readonly("hessian",&QpProblem::hessian).def_readonly("gradient",&QpProblem::gradient)
      .def_readonly("constraints",&QpProblem::constraints).def_readonly("lower",&QpProblem::lower)
      .def_readonly("upper",&QpProblem::upper).def_readonly("row_groups",&QpProblem::row_groups);
    py::class_<WholeBodyController>(m,"WholeBodyController")
      .def(py::init<RigidModel&,const Vec&,double,const Mat&>(),py::keep_alive<1,2>())
      .def("reset_derivatives",&WholeBodyController::reset_derivatives)
      .def_property_readonly("last_failed_problem",&WholeBodyController::last_failed_problem)
      .def("project_policy",&WholeBodyController::project_policy,py::arg("desired_torque"),py::arg("com_acceleration"),
        py::arg("contacts"),py::arg("measured_load"),py::arg("implicit_acceleration_gain")=Vec(),py::arg("joint_velocity_damper_gain")=0.,py::arg("vertical_com_weight")=25.,py::arg("support_masks")=Eigen::Vector2i::Zero(),py::arg("joint_preview_horizon")=0.,py::arg("joint_preview_margin")=.02,py::arg("horizontal_com_weight")=25.,py::arg("hard_contact_translation")=false,py::arg("policy_torque_weight")=100.,
        py::arg("angular_momentum_rate_reference")=V3::Zero(),py::arg("centroidal_moment_weight")=0.,py::arg("upright_weight")=0.,py::arg("joint_policy_weights")=Vec())
      .def("solve",&WholeBodyController::solve,py::arg("com"),py::arg("com_velocity"),py::arg("com_acceleration"),
        py::arg("torso"),py::arg("foot_position"),py::arg("foot_velocity"),py::arg("foot_acceleration"),
        py::arg("foot_rotation"),py::arg("contacts"),py::arg("normals"),py::arg("friction"),
        py::arg("hand_targets")=Mat(0,3),py::arg("hand_bodies")=std::vector<std::string>{},py::arg("pelvis_reference")=Mat(0,0),
        py::arg("joint_position_reserve")=0.,py::arg("joint_barrier_gain")=0.,py::arg("material_contact_kinematics")=false,
        py::arg("angular_momentum_rate_reference")=V3::Zero(),py::arg("centroidal_moment_weight")=0.,py::arg("moment_on_degenerate_support_only")=false,
        py::arg("com_task_weight")=30.,py::arg("contact_force_reference")=Mat(0,3),py::arg("contact_force_weight")=0.,py::arg("knee_position_reserve")=0.,
        py::arg("foot_angular_velocity")=Mat(0,3),py::arg("foot_angular_acceleration")=Mat(0,3),py::arg("posture_reference")=Vec());
    py::class_<GaitReference>(m,"GaitReference").def_readonly("phase",&GaitReference::phase)
      .def_readonly("swing_peak",&GaitReference::swing_peak).def_readonly("swing_side",&GaitReference::swing_side)
      .def_readonly("feet",&GaitReference::feet).def_readonly("foot_velocity",&GaitReference::foot_velocity)
      .def_readonly("foot_acceleration",&GaitReference::foot_acceleration).def_readonly("rotation",&GaitReference::rotation)
      .def_readonly("contacts",&GaitReference::contacts).def_readonly("com",&GaitReference::com)
      .def_readonly("com_velocity",&GaitReference::com_velocity).def_readonly("com_acceleration",&GaitReference::com_acceleration)
      .def_readonly("completed_steps",&GaitReference::completed_steps).def_readonly("ready",&GaitReference::ready).def_readonly("failed",&GaitReference::failed);
    py::class_<ContactGait>(m,"ContactGait").def(py::init<const ModelState&,double>())
      .def("begin_step",&ContactGait::begin_step,py::arg("swing"),py::arg("position"),py::arg("orientation"),py::arg("now"),py::arg("state"),py::arg("shift_com")=Vec())
      .def("update",&ContactGait::update).def("shift_odom",&ContactGait::shift_odom)
      .def("preview_com",&ContactGait::preview_com,py::arg("now"),py::arg("state"),py::arg("horizon")=12,py::arg("dt")=.06);
}
