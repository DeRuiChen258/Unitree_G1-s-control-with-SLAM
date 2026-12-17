#include "visual/behavior.hpp"
#include <cmath>
#include <stdexcept>
#include <algorithm>
namespace visual {
VisualMotionSelector::VisualMotionSelector(double fast,double hiking,double transition,double dwell)
 :fast_speed_(fast),hiking_speed_(hiking),transition_(transition),dwell_(dwell){
    if(!std::isfinite(fast)||!std::isfinite(hiking)||fast<=hiking||hiking<=0||fast>2.||!std::isfinite(transition)||transition<=0||transition>2.
       ||!std::isfinite(dwell)||dwell<0||dwell>2.)throw std::invalid_argument("visual motion selector configuration");
}
MotionSelection VisualMotionSelector::update(const MotionFeedback& f){
    if(!std::isfinite(f.now)||f.now<0||f.now<last_time_||!std::isfinite(f.vision_age)||f.vision_age<0||!std::isfinite(f.speed)||f.speed<0
       ||!std::isfinite(f.heading_error)||!std::isfinite(f.tilt)||f.tilt<0||!std::isfinite(f.goal_distance)||f.goal_distance<0)
        throw std::invalid_argument("visual motion feedback schema/time");
    double dt=last_time_<0?.02:std::min(.05,f.now-last_time_);last_time_=f.now;
    bool fresh=f.tracking&&f.vision_age<=.3,terrain=fresh&&f.terrain_clear&&f.depth_ready;
    bool fast=fresh&&f.flat_clear&&std::abs(f.heading_error)<.10&&f.tilt<.25&&f.goal_distance>2.;
    if(fast){if(flat_since_<0)flat_since_=f.now;}else flat_since_=-1;
    if(f.tilt>.7)latched_=true;
    MotionSelection out;
    if(latched_){out.state="SAFE_STOP";out.reason="estimated tilt outside recoverable envelope";out.fast_weight=alpha_;out.safe_stop=true;return out;}
    std::string reason="observed terrain reference";
    if(state_=="OBSERVE"){
        if(fast)state_="FAST";
        else if(terrain)state_="HOLD";
        else{out.state="OBSERVE";out.reason="waiting for fresh observed support";out.fast_weight=alpha_;return out;}
    }
    if(state_=="FAST"&&!fast){state_="BRAKE_FAST";reason="brake before unknown, terrain, turn or goal";}
    if(state_=="BLEND_FAST"){
        if(!fast){state_="BRAKE_FAST";reason="flat corridor changed during handoff";}
        else{alpha_=std::min(1.,alpha_+dt/transition_);if(alpha_>=1.)state_="FAST";}
    }else if(state_=="BLEND_HIKING"){
        if(!terrain||f.goal_distance<=.64){state_="HOLD";reason="fresh terrain support unavailable";}
        else{alpha_=std::max(0.,alpha_-dt/transition_);if(alpha_<=0.)state_="HIKING";}
    }else if(state_=="HIKING"){
        if(!terrain||f.goal_distance<=.64){state_="HOLD";reason="brake on stale vision or completed approach";}
        else if(fast&&f.now-flat_since_>=dwell_&&f.double_support&&f.speed<.4){state_="BLEND_FAST";reason="observed flat corridor stable; blend references";}
    }else if(state_=="BRAKE_FAST"||state_=="HOLD"){
        if(fast&&f.now-flat_since_>=dwell_&&f.double_support){state_=alpha_>=1.?"FAST":"BLEND_FAST";reason="fresh flat corridor verified";}
        else if(!fast&&terrain&&f.goal_distance>.7&&f.double_support&&f.speed<=.3){state_="BLEND_HIKING";reason="measured braking complete; blend to depth reference";}
        else if(f.speed<.12)state_="HOLD";
    }
    out.state=state_;out.reason=reason;out.fast_weight=alpha_;
    if(fast&&(state_=="FAST"||state_=="BLEND_FAST"))out.fast_target=fast_speed_;
    if(terrain&&f.goal_distance>.64&&(state_=="HIKING"||state_=="BLEND_HIKING"||state_=="BLEND_FAST"))out.hiking_target=hiking_speed_;
    if(!fresh){out.fast_target=out.hiking_target=0.;out.reason="visual feedback stale; controlled brake";}
    return out;
}
void BehaviorPlanner::start(const std::string& instruction){
    if(instruction!="reach_green"&&instruction!="pick_red"&&instruction!="carry_red"&&instruction!="place_red")
        throw std::invalid_argument("unsupported semantic instruction");
    if(active_)throw std::logic_error("cancel the active instruction before replacement");
    instruction_=instruction;active_=true;latched_=false;state_="OBSERVE";seen_tracking_=false;
    recovery_start_=arrival_start_=-1;
}
BehaviorDecision BehaviorPlanner::update(const BehaviorFeedback& f){
    if(!std::isfinite(f.now)||f.now<0||f.now<last_time_||!std::isfinite(f.vision_age)||f.vision_age<0
      ||!std::isfinite(f.speed)||!std::isfinite(f.heading_error)||!std::isfinite(f.support_delta)||!std::isfinite(f.tilt)
      ||!f.position.allFinite()||!f.goal.allFinite()||!f.target.allFinite())throw std::invalid_argument("behavior observation schema/time");
    last_time_=f.now;BehaviorDecision out;
    auto result=[&](const char* state,const char* reason){state_=state;out.state=state;out.reason=reason;return out;};
    if(!active_){out.complete=state_=="TASK_COMPLETE";return result(out.complete?"TASK_COMPLETE":"IDLE","no active motion instruction");}
    if(f.cancel){active_=false;return result("IDLE","instruction cancelled; hold measured stance");}
    if(latched_){out.safe_stop=true;return result("SAFE_STOP","latched controller failure");}
    if(f.tilt>.7){latched_=true;out.safe_stop=true;return result("SAFE_STOP","estimated tilt exceeds recoverable envelope");}
    if(f.gait_failed||!f.solver_ok||!f.tracking||f.vision_age>.5){
        arrival_start_=-1;
        if(!seen_tracking_&&!f.gait_failed&&f.solver_ok)return result("OBSERVE","waiting for first valid visual localization");
        if(recovery_start_<0)recovery_start_=f.now;
        if(f.now-recovery_start_>2.||f.gait_failed){latched_=true;out.safe_stop=true;return result("SAFE_STOP","recovery exhausted; do not reuse old references");}
        return result(f.solver_ok?"LOCALIZE":"RECOVERY",f.solver_ok?"visual state stale; hold and reacquire":"solver rejected reference; hold and replan");
    }
    seen_tracking_=true;
    if(recovery_start_>=0){recovery_start_=-1;return result("REPLAN","fresh tracking recovered; request a new path");}
    bool manipulation=instruction_!="reach_green";
    if(manipulation&&!f.target_held){
        if(!f.target_visible){out.allow_step=f.gait_ready;return result("SEARCH_TARGET","red target absent; explore observed support");}
        out.has_goal=true;out.goal=f.target;
        if((f.target-f.position).head<2>().norm()<.505&&f.stance&&f.speed<.08){
            return result(f.grasp_verified?"VERIFY_GRASP":"GRASP","target reachable; require real hand contact and observed lift");}
    }else if(manipulation){
        if(!f.grasp_verified)return result("VERIFY_GRASP","hold and verify observed object follows measured hands");
        if(instruction_=="pick_red"){active_=false;out.complete=true;return result("TASK_COMPLETE","physical grasp feedback verified");}
        if(instruction_=="place_red"&&f.placed_verified){active_=false;out.complete=true;return result("TASK_COMPLETE","released object verified stable");}
        if(!f.goal_visible)return result("SEARCH_TARGET","carry requires an observed green destination");
        out.has_goal=true;out.goal=f.goal;
    }else if(f.goal_visible){out.has_goal=true;out.goal=f.goal;}
    if((!manipulation || (f.target_held && f.grasp_verified))&&out.has_goal&&(out.goal-f.position).head<2>().norm()<.85&&f.stance&&f.speed<.08){
        if(arrival_start_<0)arrival_start_=f.now;
        if(manipulation)return result("PLACE","destination reached with verified held object");
        if(f.now-arrival_start_>.3){active_=false;out.complete=true;return result("TASK_COMPLETE","observed destination reached in stable double support");}
        return result("PLAN_PATH","verify stable visual goal arrival");
    }
    arrival_start_=-1;
    if(!out.has_goal){out.allow_step=f.gait_ready;return result(manipulation?"SEARCH_TARGET":"EXPLORE","select a reachable observed frontier");}
    if(!f.path_valid)return result("PLAN_PATH","observed goal requires a new collision-checked path");
    out.allow_step=f.gait_ready;
    if(std::abs(f.heading_error)>.12)return result("TURN","path tangent requires feedback-controlled turning");
    if(f.obstacle_blocked)return result("AVOID_OBSTACLE","follow replanned obstacle-inflated path");
    if(f.support_delta>.045)return result("CLIMB_STAIRS","next observed support is higher");
    if(f.support_delta<-.045)return result("DESCEND_STAIRS","next observed support is lower");
    if(std::abs(f.support_delta)>.015)return result("TRAVERSE_TERRAIN","adapt to observed uneven support");
    return result(manipulation?(f.target_held?"CARRY":"APPROACH_TARGET"):"WALK","follow current observed path");
}
}
