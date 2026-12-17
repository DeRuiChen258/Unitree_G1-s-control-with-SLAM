#pragma once
#include "visual/control.hpp"
namespace visual {
struct GaitReference {
    std::string phase="READY";Eigen::Matrix<double,2,3> feet,foot_velocity,foot_acceleration;
    std::vector<M3> rotation;Eigen::Vector2i contacts;
    V3 com,com_velocity=V3::Zero(),com_acceleration=V3::Zero();
    int completed_steps=0;bool ready=true,failed=false;
    V3 swing_peak=V3::Zero();int swing_side=-1;
};
class ContactGait {
    Eigen::Matrix<double,2,3> anchors_;std::vector<M3> rotation_;
    V3 standing_com_,com_start_,foot_start_=V3::Zero(),target_=V3::Zero(),peak_=V3::Zero(),load_com_goal_=V3::Zero();
    M3 target_rotation_=M3::Identity();
    double height_,mass_,stage_start_=0,ready_since_=-1,last_time_=-1;
    int swing_=-1,steps_=0;std::string phase_="READY";bool failed_=false;
    double settle_progress_=0.;bool settle_support_ok_=false;
    double last_touch_[2]={-1,-1};
    V3 shift_goal_=V3::Zero();bool has_shift_goal_=false;
public:
    ContactGait(const ModelState&,double now);
    bool begin_step(int swing,const V3& position,const M3& orientation,double now,const ModelState& state,const Vec& shift_com=Vec());
    void shift_odom(const M3& yaw_rotation,const V3& translation);
    GaitReference update(double now,const ModelState&,const Eigen::Vector2i& contact,const Eigen::Vector2d& load);
    Mat preview_com(double now,const ModelState&,int horizon=12,double dt=.06)const;
};
}
