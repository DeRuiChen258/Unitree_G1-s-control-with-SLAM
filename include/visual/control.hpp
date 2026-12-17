#pragma once
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Eigen/LU>
#include <Eigen/QR>
#include "visual/mujoco_compat.hpp"
#include <memory>
#include <string>
#include <vector>
#include <utility>
namespace visual {
using Vec=Eigen::VectorXd;using Mat=Eigen::MatrixXd;using V3=Eigen::Vector3d;using M3=Eigen::Matrix3d;
class JointReferenceGovernor {
    Vec lower_,upper_,speed_,reference_;double dt_;bool initialized_=false;
public:
    JointReferenceGovernor(const Vec& lower,const Vec& upper,const Vec& speed,double dt);
    void reset(const Vec& measured);
    void set_speed(const Vec& speed);
    Vec step(const Vec& target);
};
Mat support_polygon(const Eigen::Matrix<double,2,3>&,const std::vector<M3>&,const Eigen::Vector2i&);
Mat support_polygon_from_points(const Mat&);
struct QpResult {Vec x;std::string status;int code=0,iterations=0;double primal=0,dual=0,objective=0,wall_ms=0,violation=0;bool valid=false;};
class DenseQp {
    struct Impl;std::unique_ptr<Impl> impl_;
public:
    DenseQp();~DenseQp();
    void reset();
    QpResult solve(const Mat&,const Vec&,const Mat&,const Vec&,const Vec&,double tolerance=1e-5,double time_limit=.02);
};
struct ModelState {V3 com,velocity;M3 torso;Eigen::Matrix<double,2,3> feet;
                   std::vector<M3> foot_rotation;std::vector<Mat> sole_points;Eigen::Vector2d lowest_sole_height;double mass=0;};
struct ContactKinematics {Eigen::Matrix<double,2,3> points,velocity,local_points;Eigen::Vector2i modes;};
struct FootIkResult {bool valid=false;Vec joints;V3 base_position=V3::Zero();M3 torso=M3::Identity(),pelvis=M3::Identity();double position_error=0,rotation_error=0,minimum_margin=0;int iterations=0;};
class ActiveSetQp {
    struct Impl;std::unique_ptr<Impl> impl_;
public:
    ActiveSetQp();~ActiveSetQp();void reset();
    QpResult solve(const Mat&,const Vec&,const Mat&,const Vec&,const Vec&,double tolerance=1e-6,double time_limit=.02);
};
/* Model is loaded from the robot's own CAD/MJCF. Its mjData is a private
   kinematic workspace filled ONLY from estimated base and encoder inputs.
   It never references a simulator, unknown terrain, raycast or scene query. */
class RigidModel {
    mjModel* model_=nullptr;mjData* data_=nullptr;
    std::vector<int> joints_,qi_,vi_,feet_;int pelvis_=-1,torso_=-1;
    std::vector<std::pair<int,int>> separation_pairs_;
public:
    std::vector<std::string> names;
    explicit RigidModel(const std::string&);~RigidModel();
    void update(const V3&,const Eigen::Vector4d&,const V3&,const V3&,const Vec&,const Vec&);
    ModelState state()const;
    Mat jacobian(int body,const V3& point,bool angular=false)const;
    Mat mass_matrix()const;
    Vec bias()const;
    Vec joint_positions()const;Vec joint_velocities()const;
    Mat limits()const;Mat motor_limits()const;
    int nv()const{return model_->nv;}int nu()const{return model_->nu;}
    const std::vector<int>& velocity_indices()const{return vi_;}
    int foot(int side)const{return feet_.at(side);}
    int torso()const{return torso_;}
    M3 rotation(int body)const;
    V3 body_position(int body)const;
    Mat jacobian_dot(int body,const V3& point,bool angular=false)const;
    Mat com_jacobian()const;
    Vec generalized_velocity()const;
    int body_id(const std::string&)const;
    Mat self_collision_spheres()const;
    Mat self_geometry_boxes()const;
    Mat self_separation(double clearance=.015,double horizon=.12,bool broad_phase=true)const;
    V3 angular_momentum()const;
    ContactKinematics contact_kinematics(const M3& estimated_world_base_rotation,const Eigen::Vector2i& support_masks=Eigen::Vector2i::Zero())const;
    Mat sole_candidates(int side,const V3& up=V3::UnitZ())const;
    Mat sole_force_points(int side,int mask=0)const;
    FootIkResult foot_ik(int side,const V3& position,const M3& rotation)const;
    FootIkResult stance_ik(const V3& com,const Eigen::Matrix<double,2,3>& feet,
                          const std::vector<M3>& rotations,const M3& pelvis)const;
};
struct Estimate {V3 position=V3::Zero(),velocity=V3::Zero();Eigen::Quaterniond orientation=Eigen::Quaterniond::Identity();
                 Eigen::Matrix<double,15,15> covariance=Eigen::Matrix<double,15,15>::Identity()*.01;
                 bool initialized=false;double timestamp=-1;};
class StateEstimator {
    Estimate state_;V3 accel_bias_=V3::Zero(),gyro_bias_=V3::Zero();
    V3 anchors_[2]={V3::Zero(),V3::Zero()};bool touching_[2]={false,false};
public:
    Estimate state()const{return state_;}
    void initialize(const V3&,const Eigen::Vector4d&,double);
    Estimate propagate(const V3& acceleration,const V3& gyro,double timestamp);
    Estimate contact_update(const Eigen::Matrix<double,2,3>& feet_body,
        const Eigen::Matrix<double,2,3>& foot_velocity_body,const Eigen::Vector2i& contacts,const V3& omega);
    Estimate vision_update(const V3& position,const Eigen::Vector4d& quaternion,double variance);
    void reset_contact(int side);
    void shift_contact(int side,const V3& estimated_anchor_displacement);
};
struct MpcResult {QpResult qp;Mat position,velocity,acceleration,zmp;V3 next_position,next_velocity,next_acceleration;};
struct CentroidalResult {QpResult qp;Mat position,velocity,momentum,forces,raw_solver_forces,contact_moments,contact_point_forces;Vec realized_contact_variables;V3 next_acceleration;double inactive_force_roundoff_N=0,realized_constraint_violation=0;};
class CentroidalMpc {
    ActiveSetQp solver_;int horizon_;double dt_;
public:
    CentroidalMpc(int horizon=12,double dt=.06);
    CentroidalResult solve(const V3& position,const V3& velocity,const V3& momentum_per_mass,double mass,
                          const V3& velocity_reference,double ground_height,const Mat& foot_positions,const Eigen::MatrixXi& contacts,
                          const Mat& ground_height_plan=Mat(0,2),const std::vector<Mat>& support_vertices={},const Mat& state_reference=Mat(0,6),
                          const Mat& minimum_normal_force_plan=Mat(0,2));
};
class LipmMpc {
    DenseQp solver_;int horizon_;double dt_;
public:
    LipmMpc(int horizon=25,double dt=.04);
    MpcResult solve(const V3& position,const V3& velocity,const Mat& reference,
                    const Mat& support_lower,const Mat& support_upper,const Vec& height,const Mat& support_faces=Mat(0,3));
};
struct WbcResult {QpResult qp;Vec torque,acceleration,velocity_damper_slack;Eigen::Matrix<double,8,3> forces;Mat force_positions;double dynamics_residual=0,centroidal_moment_weight_applied=0;Eigen::Vector2i contact_kinematic_rank=Eigen::Vector2i::Zero();};
struct QpProblem {Mat hessian,constraints;Vec gradient,lower,upper;std::vector<std::string> row_groups;};
class WholeBodyController {
    RigidModel& model_;ActiveSetQp solver_;Mat previous_com_jac_;Vec nominal_;
    double dt_;Mat actuator_limits_;
    Eigen::Vector2i previous_contacts_{-1,-1};
    std::shared_ptr<QpProblem> failed_problem_;
public:
    WholeBodyController(RigidModel&,const Vec& nominal,double dt,const Mat& actuator_limits);
    void reset_derivatives(){previous_com_jac_.resize(0,0);}
    std::shared_ptr<QpProblem> last_failed_problem()const{return failed_problem_;}
    WbcResult solve(const V3& com,const V3& com_velocity,const V3& com_acceleration,
        const M3& torso,const Eigen::Matrix<double,2,3>& foot_position,
        const Eigen::Matrix<double,2,3>& foot_velocity,const Eigen::Matrix<double,2,3>& foot_acceleration,
        const std::vector<M3>& foot_rotation,const Eigen::Vector2i& contacts,
        const Eigen::Matrix<double,2,3>& normals,double friction,
        const Mat& hand_targets=Mat(0,3),const std::vector<std::string>& hand_bodies={},const Mat& pelvis_reference=Mat(0,0),
        double joint_position_reserve=0.,double joint_barrier_gain=0.,bool material_contact_kinematics=false,
        const V3& angular_momentum_rate_reference=V3::Zero(),double centroidal_moment_weight=0.,bool moment_on_degenerate_support_only=false,
        double com_task_weight=30.,const Mat& contact_force_reference=Mat(0,3),double contact_force_weight=0.,double knee_position_reserve=0.,
        const Mat& foot_angular_velocity=Mat(0,3),const Mat& foot_angular_acceleration=Mat(0,3),const Vec& posture_reference=Vec());
    WbcResult project_policy(const Vec& desired_torque,const V3& com_acceleration,
                             const Eigen::Vector2i& contacts,const Eigen::Vector2d& measured_load,
                             const Vec& implicit_acceleration_gain=Vec(),double joint_velocity_damper_gain=0.,double vertical_com_weight=25.,
                             const Eigen::Vector2i& support_masks=Eigen::Vector2i::Zero(),double joint_preview_horizon=0.,double joint_preview_margin=.02,double horizontal_com_weight=25.,bool hard_contact_translation=false,double policy_torque_weight=100.,
                             const V3& angular_momentum_rate_reference=V3::Zero(),double centroidal_moment_weight=0.,double upright_weight=0.,
                             const Vec& joint_policy_weights=Vec());
};
}
