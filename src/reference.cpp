#include "visual/control.hpp"
#include <cmath>
#include <stdexcept>

namespace visual {
JointReferenceGovernor::JointReferenceGovernor(const Vec& lower,const Vec& upper,const Vec& speed,double dt)
 :lower_(lower),upper_(upper),speed_(speed),dt_(dt){
    if(!lower.size()||upper.size()!=lower.size()||speed.size()!=lower.size()
       ||!lower.allFinite()||!upper.allFinite()||!speed.allFinite()||(lower.array()>=upper.array()).any()
       ||(speed.array()<=0).any()||!std::isfinite(dt)||dt<=0||dt>.02)throw std::invalid_argument("joint reference governor schema");
}
void JointReferenceGovernor::reset(const Vec& measured){
    if(measured.size()!=lower_.size()||!measured.allFinite()||(measured.array()<lower_.array()).any()
       ||(measured.array()>upper_.array()).any())throw std::invalid_argument("joint reference governor reset");
    reference_=measured;initialized_=true;
}
void JointReferenceGovernor::set_speed(const Vec& speed){
    if(speed.size()!=speed_.size()||!speed.allFinite()||(speed.array()<=0).any())throw std::invalid_argument("joint reference speed schema");
    speed_=speed;
}
Vec JointReferenceGovernor::step(const Vec& target){
    if(!initialized_)throw std::logic_error("joint reference governor is not initialized");
    if(target.size()!=reference_.size()||!target.allFinite())throw std::invalid_argument("joint reference governor target");
    Vec goal=target.cwiseMax(lower_).cwiseMin(upper_);
    reference_+=(goal-reference_).cwiseMax(-dt_*speed_).cwiseMin(dt_*speed_);
    return reference_;
}
}
