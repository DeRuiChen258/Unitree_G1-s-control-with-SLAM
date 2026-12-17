#include "visual/gait.hpp"
#include <cmath>
#include <algorithm>
#include <stdexcept>
namespace visual {
struct Smooth {double s,v,a;};
static Smooth smooth(double elapsed,double duration){
    double u=std::clamp(elapsed/duration,0.,1.);
    return {u*u*u*(10+u*(-15+6*u)),30*u*u*(1-u)*(1-u)/duration,
            60*u*(1-u)*(1-2*u)/(duration*duration)};
}
ContactGait::ContactGait(const ModelState& s,double now):anchors_(s.feet),rotation_(s.foot_rotation),standing_com_(s.com),
 com_start_(s.com),height_(s.com.z()-s.feet.col(2).mean()-.06),mass_(s.mass),stage_start_(now),last_time_(now){
    // Knee flexion leaves kinematic reach for a lifted leg while the floating
    // base transfers over one support foot. This is a posture reserve, not a
    // terrain-height prior; target support always comes from visual mapping.
    standing_com_.z()-=.06;
    // Initialization uses the gravity-aligned standing calibration support.
    // A transient first-impact foot pitch is not a terrain plane estimate.
    // Later support rotations always come from the planned landing surface.
    for(auto& R:rotation_){V3 x=R.col(0);x.z()=0.;x.normalize();R.col(0)=x;R.col(1)=V3::UnitZ().cross(x);R.col(2)=V3::UnitZ();}
}
void ContactGait::shift_odom(const M3& R,const V3& t){
    if(!R.allFinite()||!t.allFinite()||(R.transpose()*R-M3::Identity()).norm()>1e-6
       ||(R*V3::UnitZ()-V3::UnitZ()).norm()>1e-6)throw std::invalid_argument("gravity-preserving odom correction");
    anchors_=(anchors_*R.transpose()).rowwise()+t.transpose();
    for(auto& rotation:rotation_)rotation=R*rotation;
    standing_com_=R*standing_com_+t;com_start_=R*com_start_+t;
    load_com_goal_=R*load_com_goal_+t;
    if(has_shift_goal_)shift_goal_=R*shift_goal_+t;
    if(swing_>=0){foot_start_=R*foot_start_+t;target_=R*target_+t;peak_=R*peak_+t;target_rotation_=R*target_rotation_;}
}
bool ContactGait::begin_step(int side,const V3& target,const M3& orientation,double now,const ModelState& state,const Vec& shift){
    if(phase_!="READY"||failed_)return false;
    if(side<0||side>1||!target.allFinite()||!orientation.allFinite()||now<last_time_)throw std::invalid_argument("gait step");
    if(shift.size()&&(shift.size()!=3||!shift.allFinite()))throw std::invalid_argument("gait shift reference");
    has_shift_goal_=shift.size()==3;if(has_shift_goal_)shift_goal_=shift;
    if((target.head<2>()-anchors_.row(side).head<2>().transpose()).norm()>.42
      ||std::abs(target.z()-anchors_(side,2))>.23) return false;
    swing_=side;target_=target;target_rotation_=orientation;foot_start_=anchors_.row(side);
    peak_=foot_start_;peak_.z()=std::max(foot_start_.z(),target_.z())+.075;
    com_start_=state.com;stage_start_=now;ready_since_=-1;phase_="SHIFT";return true;
}
GaitReference ContactGait::update(double now,const ModelState& state,const Eigen::Vector2i& contact,const Eigen::Vector2d& load){
    if(!std::isfinite(now)||now<last_time_||!load.allFinite())throw std::invalid_argument("gait feedback");
    double feedback_dt=now-last_time_;last_time_=now;GaitReference out;out.feet=anchors_;out.foot_velocity.setZero();out.foot_acceleration.setZero();
    out.rotation=rotation_;out.contacts=contact;out.com=standing_com_;out.completed_steps=steps_;
    for(int i=0;i<2;++i){
        if(contact[i])last_touch_[i]=now;
        // A verified flat stance can be unloaded during a transfer without
        // ceasing to be a planned support. Retain it while encoder/estimator
        // FK stays at its measured anchor; LIFT explicitly releases the foot.
        else if(last_touch_[i]>=0&&std::abs(state.feet(i,2)-anchors_(i,2))<.012)
            out.contacts[i]=1;
    }
    out.ready=phase_=="READY";out.failed=failed_;out.phase=phase_;
    out.swing_peak=peak_;out.swing_side=swing_;
    if(failed_)return out;
    if(phase_=="READY"){
        auto s=smooth(now-stage_start_,1.);
        out.com=com_start_+s.s*(standing_com_-com_start_);
        out.com_velocity=s.v*(standing_com_-com_start_);out.com_acceleration=s.a*(standing_com_-com_start_);
        out.ready=now-stage_start_>=1.&&(state.com-standing_com_).norm()<.02&&state.velocity.norm()<.05&&contact[0]&&contact[1];
        return out;
    }
    int stance=1-swing_;double elapsed=now-stage_start_;
    V3 stance_com=state.feet.row(stance);
    stance_com.z()=anchors_(stance,2)+height_;
    // CoM is shifted over the measured stance foot, never a timed route.
    if(phase_=="SHIFT"){
        auto s=smooth(elapsed,1.0);V3 goal=stance_com;
        // On unequal stair levels, raising the base while both feet remain
        // constrained can overextend the trailing leg. Transfer horizontally
        // at the measured double-support height, then raise after release.
        goal.z()=com_start_.z();
        if(has_shift_goal_)goal=shift_goal_;
        out.com=com_start_+s.s*(goal-com_start_);out.com_velocity=s.v*(goal-com_start_);out.com_acceleration=s.a*(goal-com_start_);
        // Stability depends on the measured support polygon, not reaching an
        // arbitrary circle around its centre. Long steps on unequal levels
        // can make that centre unreachable in double support.
        Eigen::Vector2i single=Eigen::Vector2i::Zero();single[stance]=1;
        Mat faces=support_polygon(state.feet,state.foot_rotation,single);
        double h=state.com.z()-state.feet(stance,2);
        const Eigen::Vector2d capture=state.com.head<2>()+std::sqrt(std::max(.3,h)/9.81)*state.velocity.head<2>();
        bool inside=(faces.leftCols(2)*state.com.head<2>()-faces.col(2)).maxCoeff()<-.006
          &&(faces.leftCols(2)*capture-faces.col(2)).maxCoeff()<-.006;
        const Mat& sole=state.sole_points.at(stance);Vec distances=sole*rotation_[stance].col(2);
        int patch=(distances.array()<distances.minCoeff()+.00075).count();
        bool ready=inside&&patch>=3&&state.velocity.head<2>().norm()<.055&&std::abs(state.velocity.z())<.04
          &&h>.35&&h<.82&&contact[stance]&&load[stance]>.74*mass_*9.81;
        if(ready){if(ready_since_<0)ready_since_=now;}else ready_since_=-1;
        if(elapsed>=1.&&ready_since_>=0&&now-ready_since_>=.10){
            phase_="LIFT";stage_start_=now;foot_start_=state.feet.row(swing_);com_start_=state.com;
            peak_=foot_start_;peak_.z()=std::max(foot_start_.z(),target_.z())+.075;
        }
        if(elapsed>6.){failed_=true;phase_="SAFE_STOP";}
    }else if(phase_=="LIFT"||phase_=="ADVANCE"||phase_=="LAND"){
        out.contacts[swing_]=0;out.com=stance_com;
        V3 start=foot_start_,goal=peak_;double duration=.5;
        if(phase_=="LIFT")duration+=std::abs(stance_com.z()-com_start_.z())/.25;
        if(phase_=="ADVANCE"){start=peak_;goal=target_;goal.z()=peak_.z();duration=.7;}
        if(phase_=="LAND"){
            start=target_;start.z()=peak_.z();goal=target_;duration=.9;
            duration+=std::max(0.,anchors_(stance,2)-target_.z())/.25;
            // Depth surface uncertainty and the compliant collider rest offset
            // require a bounded guarded descent, terminated by measured load.
            // Never declare touchdown just because the planned time expired.
            goal.z()-=std::min(.012,.01*std::max(0.,elapsed-duration));
        }
        auto s=smooth(elapsed,duration);
        if(phase_=="LIFT"){
            double dz=stance_com.z()-com_start_.z();out.com.z()=com_start_.z()+s.s*dz;
            out.com_velocity.z()=s.v*dz;out.com_acceleration.z()=s.a*dz;
        }else if(phase_=="LAND"){
            double dz=std::min(anchors_(stance,2),target_.z())-anchors_(stance,2);
            out.com.z()+=s.s*dz;out.com_velocity.z()=s.v*dz;out.com_acceleration.z()=s.a*dz;
        }
        out.feet.row(swing_)=(start+s.s*(goal-start)).transpose();
        out.foot_velocity.row(swing_)=(s.v*(goal-start)).transpose();
        out.foot_acceleration.row(swing_)=(s.a*(goal-start)).transpose();
        if(phase_=="LAND"&&elapsed>=duration&&elapsed<duration+1.2)out.foot_velocity(swing_,2)=-.01;
        out.rotation[swing_]=target_rotation_;
        if(phase_=="LIFT"&&elapsed>=duration&&state.feet(swing_,2)>peak_.z()-.015
           &&state.lowest_sole_height[swing_]>std::max(foot_start_.z(),target_.z())+.015
           &&std::abs(state.com.z()-stance_com.z())<.025){
            phase_="ADVANCE";stage_start_=now;
        }else if(phase_=="ADVANCE"&&elapsed>=duration&&(state.feet.row(swing_).head<2>().transpose()-target_.head<2>()).norm()<.02){
            phase_="LAND";stage_start_=now;ready_since_=-1;
        }else if(phase_=="LAND"){
            // Detect physical touchdown before asking the new foot to carry
            // weight. Requiring 10% body load while its planned force is zero
            // deadlocks LAND and fights the actual floor contact.
            bool landed=contact[swing_]&&load[swing_]>5.&&std::abs(state.feet(swing_,2)-target_.z())<.035;
            if(landed){if(ready_since_<0)ready_since_=now;}else ready_since_=-1;
            if(ready_since_>=0&&now-ready_since_>.08){
                anchors_.row(swing_)=state.feet.row(swing_);
                // First edge contact is not the final support orientation.
                // Keep the visually planned sole plane while loading, rather
                // than permanently welding the foot in a transient rolled pose.
                // The visual plane guided the guarded descent; the loaded
                // sole now measures the actual support. Retaining visual z
                // can lift a newly touched foot by a few mm and unload it.
                // Preserve the planned orientation, correcting its reference
                // height using only own-CAD geometry and measured touchdown.
                const Mat& sole=state.sole_points.at(swing_);
                Mat local=(sole.rowwise()-state.feet.row(swing_))*state.foot_rotation[swing_];
                double flat_offset=(local*target_rotation_.transpose()).col(2).minCoeff();
                anchors_(swing_,2)=sole.col(2).minCoeff()-flat_offset;rotation_[swing_]=target_rotation_;
                // Touchdown is not yet a load-bearing double support. Keep
                // the old support until the new sole sustains measured load.
                phase_="LOAD_SUPPORT";stage_start_=now;com_start_=state.com;ready_since_=-1;
                V3 delta=anchors_.colwise().mean().transpose()-com_start_;delta.z()=0.;delta*=.2;
                delta*=std::min(1.,.02/std::max(.02,delta.norm()));load_com_goal_=com_start_+delta;
            }
        }
        if(!out.contacts[stance]||elapsed>3.){failed_=true;phase_="SAFE_STOP";}
    }else if(phase_=="LOAD_SUPPORT"){
        auto s=smooth(elapsed,.8);out.com=com_start_+s.s*(load_com_goal_-com_start_);
        out.com_velocity=s.v*(load_com_goal_-com_start_);out.com_acceleration=s.a*(load_com_goal_-com_start_);
        out.feet=anchors_;out.rotation=rotation_;
        // A bounded compliant descent can reacquire a just-unloaded sole;
        // this is a reference only, never a fictitious force/contact prior.
        out.feet(swing_,2)-=std::min(.002,.001*elapsed);out.foot_velocity(swing_,2)=elapsed<2.?-.001:0.;
        const Mat& sole=state.sole_points.at(swing_);Vec levels=sole*rotation_[swing_].col(2);
        bool loaded=contact[0]&&contact[1]&&load[swing_]>.05*mass_*9.81&&load[stance]>.6*mass_*9.81
            &&(levels.array()<levels.minCoeff()+.00075).count()>=3&&state.velocity.norm()<.05;
        if(loaded){if(ready_since_<0)ready_since_=now;}else ready_since_=-1;
        if(elapsed>=.8&&ready_since_>=0&&now-ready_since_>=.12){
            anchors_(swing_,2)=out.feet(swing_,2);phase_="SETTLE";stage_start_=now;com_start_=state.com;
            settle_progress_=0.;settle_support_ok_=true;
        }
        if(elapsed>3.){failed_=true;phase_="SAFE_STOP";}
    }else if(phase_=="SETTLE"){
        // LOAD_SUPPORT already verified substantial load. Continuing transfer
        // needs measured contact, not that same preload before the CoM moves.
        settle_support_ok_=contact[0]&&contact[1]&&load.minCoeff()>5.;
        if(settle_support_ok_)settle_progress_+=feedback_dt;
        V3 goal=anchors_.colwise().mean();goal.z()+=height_;auto s=smooth(settle_progress_,1.);
        if(!settle_support_ok_){s.v=0.;s.a=0.;}
        out.com=com_start_+s.s*(goal-com_start_);out.com_velocity=s.v*(goal-com_start_);out.com_acceleration=s.a*(goal-com_start_);
        out.feet=anchors_;out.rotation=rotation_;
        if(settle_progress_>=1.&&contact[0]&&contact[1]&&(state.com.head<2>()-goal.head<2>()).norm()<.035&&state.velocity.norm()<.08){
            phase_="READY";standing_com_=goal;com_start_=goal;stage_start_=now-1.;++steps_;swing_=-1;
        }
        if(elapsed>5.){failed_=true;phase_="SAFE_STOP";}
    }
    // SETTLE completion is not permission to launch the next step in this
    // same update. The READY branch must check full 3D CoM and velocity first.
    out.phase=phase_;out.failed=failed_;out.ready=false;out.completed_steps=steps_;return out;
}
Mat ContactGait::preview_com(double now,const ModelState& state,int horizon,double dt)const{
    if(!std::isfinite(now)||now<last_time_||horizon<2||horizon>40||!std::isfinite(dt)||dt<=0||dt>.1
       ||!state.com.allFinite()||!state.feet.allFinite()||failed_)throw std::invalid_argument("gait COM preview");
    Mat out(horizon,6);
    for(int k=0;k<horizon;++k){double elapsed=now+k*dt-stage_start_;V3 com=standing_com_,velocity=V3::Zero();
        if(phase_=="READY"){
            auto s=smooth(elapsed,1.);com=com_start_+s.s*(standing_com_-com_start_);velocity=s.v*(standing_com_-com_start_);
        }else if(phase_=="LOAD_SUPPORT"){
            auto s=smooth(elapsed,.8);com=com_start_+s.s*(load_com_goal_-com_start_);velocity=s.v*(load_com_goal_-com_start_);
        }else if(phase_=="SETTLE"){
            V3 goal=anchors_.colwise().mean();goal.z()+=height_;
            auto s=smooth(settle_progress_+(settle_support_ok_?k*dt:0.),1.);
            if(!settle_support_ok_)s.v=0.;
            com=com_start_+s.s*(goal-com_start_);velocity=s.v*(goal-com_start_);
        }else{
            int stance=1-swing_;if(stance<0||stance>1)throw std::logic_error("gait preview stance");
            V3 stance_com=state.feet.row(stance);stance_com.z()=anchors_(stance,2)+height_;com=stance_com;
            if(phase_=="SHIFT"){
                V3 goal=stance_com;goal.z()=com_start_.z();if(has_shift_goal_)goal=shift_goal_;
                auto s=smooth(elapsed,1.);com=com_start_+s.s*(goal-com_start_);velocity=s.v*(goal-com_start_);
            }else if(phase_=="LIFT"){
                double dz=stance_com.z()-com_start_.z();auto s=smooth(elapsed,.5+std::abs(dz)/.25);
                com.z()=com_start_.z()+s.s*dz;velocity.z()=s.v*dz;
            }else if(phase_=="LAND"){
                double dz=std::min(anchors_(stance,2),target_.z())-anchors_(stance,2);
                auto s=smooth(elapsed,.9+std::max(0.,anchors_(stance,2)-target_.z())/.25);
                com.z()+=s.s*dz;velocity.z()=s.v*dz;
            }
        }
        out.row(k).head<3>()=com.transpose();out.row(k).tail<3>()=velocity.transpose();
    }
    // Preview clamps the CURRENT phase; it does not invent future support,
    // advance the FSM or alter the measured touchdown/transfer conditions.
    return out;
}

}
