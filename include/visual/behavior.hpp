#pragma once
#include <Eigen/Core>
#include <string>
namespace visual {
struct BehaviorFeedback {
    double now=0,vision_age=1e9,speed=0,heading_error=0,support_delta=0,tilt=0;
    bool tracking=false,stance=false,gait_ready=false,gait_failed=false,solver_ok=true,cancel=false;
    bool goal_visible=false,target_visible=false,target_held=false,grasp_verified=false,placed_verified=false;
    bool path_valid=false,obstacle_blocked=false;
    Eigen::Vector3d position=Eigen::Vector3d::Zero(),goal=Eigen::Vector3d::Zero(),target=Eigen::Vector3d::Zero();
};
struct BehaviorDecision {
    std::string state="IDLE",reason="no active instruction";
    bool allow_step=false,has_goal=false,complete=false,safe_stop=false;
    Eigen::Vector3d goal=Eigen::Vector3d::Zero();
};
class BehaviorPlanner {
    std::string instruction_,state_="IDLE";bool active_=false,latched_=false,seen_tracking_=false;
    double last_time_=-1,recovery_start_=-1,arrival_start_=-1;
public:
    void start(const std::string& instruction);
    BehaviorDecision update(const BehaviorFeedback& feedback);
};
struct MotionFeedback {
    double now=0,vision_age=1e9,speed=0,heading_error=0,tilt=0,goal_distance=1e9;
    bool tracking=false,flat_clear=false,terrain_clear=false,depth_ready=false,double_support=false;
};
struct MotionSelection {
    std::string state="OBSERVE",reason="waiting for observations";
    double fast_weight=1.,fast_target=0,hiking_target=0;bool safe_stop=false;
};
class VisualMotionSelector {
    double fast_speed_,hiking_speed_,transition_,dwell_,last_time_=-1,flat_since_=-1,alpha_=1.;
    std::string state_="OBSERVE";bool latched_=false;
public:
    VisualMotionSelector(double fast_speed=1.1,double hiking_speed=.25,double transition=.4,double dwell=.35);
    MotionSelection update(const MotionFeedback& feedback);
};
}
