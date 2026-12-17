// Synthetic feedback tests of FSM/geometry only, not a physical episode.
#include "visual/gait.hpp"
#include <stdexcept>
#include <iostream>
using namespace visual;
#define CHECK(x) do {if(!(x))throw std::runtime_error(#x);}while(0)
static void sole(ModelState& s,int side){
    Mat local(4,3);local<<-.08,-.035,0.,-.08,.035,0.,.08,-.035,0.,.08,.035,0.;
    s.sole_points[side]=(local*s.foot_rotation[side].transpose()).rowwise()+s.feet.row(side);
    s.lowest_sole_height[side]=s.sole_points[side].col(2).minCoeff();
}
int main(){
    for(double pitch:{0.,.03}){
        ModelState s;s.com=V3(0,0,.66);s.velocity.setZero();s.torso=M3::Identity();s.mass=33.;
        s.feet<<0.,.1,0.,0.,-.1,0.;s.foot_rotation={M3::Identity(),M3::Identity()};s.sole_points.resize(2);
        sole(s,0);sole(s,1);ContactGait gait(s,0.);Eigen::Vector2i contact(1,1);Eigen::Vector2d load(0.,s.mass*9.81);
        // A 3mm visual height error must not become a floating stance anchor.
        CHECK(gait.begin_step(0,V3(.2,.1,.003),M3::Identity(),0.,s));
        s.com=V3(0.,-.1,.66);gait.update(1.01,s,contact,load);
        CHECK(gait.update(1.12,s,contact,load).phase=="LIFT");
        s.com.z()=.60;s.feet(0,2)=.078;sole(s,0);contact[0]=0;
        CHECK(gait.update(1.90,s,contact,load).phase=="ADVANCE");
        s.feet(0,0)=.2;sole(s,0);CHECK(gait.update(2.62,s,contact,load).phase=="LAND");
        // The first touchdown can be a tilted edge; flatten around the real
        // loaded material height, rather than welding that transient pitch.
        s.foot_rotation[0]=Eigen::AngleAxisd(pitch,V3::UnitY()).toRotationMatrix();
        s.feet(0,2)=.08*std::sin(pitch);sole(s,0);contact[0]=1;load[0]=6.;
        gait.update(2.63,s,contact,load);CHECK(gait.update(2.72,s,contact,load).phase=="LOAD_SUPPORT");
        auto touched=gait.update(2.73,s,contact,load);CHECK(std::abs(touched.feet(0,2))<.0001);
        CHECK(touched.completed_steps==0);
        CHECK(gait.update(3.53,s,contact,load).phase=="LOAD_SUPPORT");
        // First edge touch is insufficient; flatten, acquire sustained load,
        // and only then begin shifting the CoM into double support.
        s.foot_rotation[0]=M3::Identity();s.feet(0,2)=0.;sole(s,0);load[0]=.07*s.mass*9.81;
        gait.update(3.54,s,contact,load);CHECK(gait.update(3.68,s,contact,load).phase=="SETTLE");
        auto settled=gait.update(3.69,s,contact,load);CHECK(settled.feet(0,2)<=0.&&settled.feet(0,2)>-.0021);
        CHECK((settled.rotation[0]-M3::Identity()).norm()<1e-12);
        load[0]=.5;contact[0]=0;auto paused=gait.update(3.99,s,contact,load);
        CHECK(paused.phase=="SETTLE"&&paused.com_velocity.norm()==0.);
        auto preview=gait.preview_com(3.99,s);
        for(int k=0;k<preview.rows();++k){CHECK((preview.row(k).head<3>().transpose()-paused.com).norm()<1e-12);CHECK(preview.row(k).tail<3>().norm()==0.);}
        load[0]=.07*s.mass*9.81;contact[0]=1;gait.update(4.,s,contact,load);
        // XY completion with 3cm vertical error cannot launch another step.
        s.com=V3(.1,0.,.63);load.setConstant(s.mass*9.81/2.);
        auto transition=gait.update(5.01,s,contact,load);
        CHECK(transition.phase=="READY"&&transition.completed_steps==1&&!transition.ready);
        CHECK(!gait.update(5.02,s,contact,load).ready);
        s.com.z()=.60;CHECK(gait.update(5.03,s,contact,load).ready);
    }
    std::cout<<"Measured touchdown and next-step readiness PASS\n";
}
