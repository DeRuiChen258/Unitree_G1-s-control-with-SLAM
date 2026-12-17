#include "visual/control.hpp"
#include <algorithm>
#include <array>
#include <stdexcept>
namespace visual {
WbcResult WholeBodyController::project_policy(const Vec& desired,const V3& com_acc,const Eigen::Vector2i& contact,const Eigen::Vector2d& load,const Vec& implicit_gain,double damper,double vertical_weight,const Eigen::Vector2i& support_masks,double preview,double preview_margin,double horizontal_weight,bool hard_translation,double policy_weight,const V3& momentum_rate,double moment_weight,double upright_weight,const Vec& joint_weights){
    auto& m=model_;const int nv=m.nv(),nu=m.nu();
    if(desired.size()!=nu||!desired.allFinite()||!com_acc.allFinite()||!load.allFinite())throw std::invalid_argument("policy WBC inputs");
    if(implicit_gain.size()&&(implicit_gain.size()!=nu||!implicit_gain.allFinite()||(implicit_gain.array()<0).any()))
        throw std::invalid_argument("implicit drive acceleration gain");
    if(!std::isfinite(vertical_weight)||vertical_weight<=0)throw std::invalid_argument("vertical CoM task weight");
    if(!std::isfinite(horizontal_weight)||horizontal_weight<=0)throw std::invalid_argument("horizontal CoM task weight");
    if(!std::isfinite(policy_weight)||policy_weight<=0)throw std::invalid_argument("policy torque task weight");
    if(joint_weights.size()&&(joint_weights.size()!=nu||!joint_weights.allFinite()||(joint_weights.array()<=0).any()||(joint_weights.array()>1).any()))
        throw std::invalid_argument("joint policy task weights");
    if(!momentum_rate.allFinite()||!std::isfinite(moment_weight)||moment_weight<0||!std::isfinite(upright_weight)||upright_weight<0)
        throw std::invalid_argument("centroidal moment/upright task weight");
    if(!std::isfinite(damper)||damper<0||damper*dt_>=1.)throw std::invalid_argument("joint velocity damper gain");
    if(!std::isfinite(preview)||preview<0||(preview>0&&preview<dt_)||!std::isfinite(preview_margin)||preview_margin<0)
        throw std::invalid_argument("joint preview contract");
    if(contact!=previous_contacts_){solver_.reset();previous_contacts_=contact;}
    int active=int(contact[0]!=0)+int(contact[1]!=0),nf=12*active,ns=damper>0?nu:0,nx=nv+nf+ns;
    Mat separation=m.self_separation();int nc=6+(hard_translation?3:1)*active+3*nu+21*active+separation.rows()+3*ns+(preview>0?nu:0);
    Mat P=Mat::Identity(nx,nx)*1e-3,A=Mat::Zero(nc,nx),Jf(nf,nv);
    // Keep the free-joint drive/acceleration regularization ratio invariant
    // when adjusting the policy's priority against balance tasks. Otherwise
    // reducing policy_weight also suppresses swing-joint actuation itself.
    P.topLeftCorner(nv,nv).diagonal().setConstant(1e-5*policy_weight);
    Vec gradient=Vec::Zero(nx),lo=Vec::Constant(nc,-1e20),hi=Vec::Constant(nc,1e20);
    Mat force_positions=Mat::Zero(8,3);
    Mat M=m.mass_matrix();Vec bias=m.bias(),v=m.generalized_velocity();
    int offset[2]={-1,-1},nforce=0,row=6;std::array<std::array<bool,4>,2> enabled{};
    for(int side=0;side<2;++side)if(contact[side]){
        offset[side]=nforce;nforce+=12;int body=m.foot(side);
        Mat material=m.sole_force_points(side,support_masks[side]);
        std::array<V3,4> points;
        for(int c=0;c<4;++c){points[c]=material.row(c).transpose();force_positions.row(4*side+c)=points[c].transpose();
            Jf.block(offset[side]+3*c,0,3,nv)=m.jacobian(body,points[c]);}
        V3 point=V3::Zero();int count=0;
        for(int c=0;c<4;++c){enabled[side][c]=true;point+=points[c];++count;}
        point/=count;Mat J=m.jacobian(body,point);
        V3 acceleration=-m.jacobian_dot(body,point)*v-15*J*v;
        if(hard_translation){
            // A no-slip material contact constrains three translations, not
            // the foot's three rotations. A CAD toe/heel can still roll.
            // Soft tangents otherwise permit a fictitious foot acceleration
            // and a ground reaction inconsistent with the planted foot.
            A.block(row,0,3,nv)=J;lo.segment<3>(row)=hi.segment<3>(row)=acceleration;row+=3;
        }else{
            A.block(row,0,1,nv)=J.row(2);lo[row]=hi[row]=acceleration.z();++row;
            Mat tangent=J.topRows(2);Vec reference=acceleration.head(2);
            P.topLeftCorner(nv,nv).noalias()+=16*tangent.transpose()*tangent;
            gradient.head(nv).noalias()-=16*tangent.transpose()*reference;
        }
    }
    A.block(0,0,6,nv)=M.topRows(6);A.block(0,nv,6,nf)=-Jf.leftCols(6).transpose();lo.head(6)=hi.head(6)=-bias.head(6);
    Mat motor=Mat::Zero(nu,nx);Vec motor_bias(nu);
    for(int i=0;i<nu;++i){int dof=m.velocity_indices()[i];motor.row(i).head(nv)=M.row(dof);motor.row(i).segment(nv,nf)=-Jf.col(dof).transpose();motor_bias[i]=bias[dof];}
    // Reproduce the trained drive's semi-implicit response in the objective:
    // tau = kp*(q_ref-q-dt*(dq+dt*ddq))-kd*(dq+dt*ddq).
    // Dynamics, limits and returned command still use the actual motor torque.
    Mat drive=motor;
    if(implicit_gain.size())for(int i=0;i<nu;++i)drive(i,m.velocity_indices()[i])+=implicit_gain[i];
    Vec weights=joint_weights.size()?joint_weights:Vec::Ones(nu);
    P.noalias()+=policy_weight*drive.transpose()*weights.asDiagonal()*drive;
    gradient.noalias()-=policy_weight*drive.transpose()*weights.asDiagonal()*(desired-motor_bias);
    Mat J=m.com_jacobian();
    // The translational free-base rows are m*(Jcom*ddq + dJcom*v + g).
    // Their bias gives the exact current drift, including on the first tick
    // after a visual gauge correction. A cross-frame finite difference does
    // not have that property and can reverse the requested ground reaction.
    V3 drift=bias.head<3>()/M(0,0)-V3(0,0,9.81);
    M3 com_weight=M3::Identity()*horizontal_weight;com_weight(2,2)=vertical_weight;
    P.topLeftCorner(nv,nv).noalias()+=J.transpose()*com_weight*J;
    gradient.head(nv).noalias()-=J.transpose()*com_weight*(com_acc-drift);
    if(moment_weight>0){
        Mat moment=Mat::Zero(3,nx);V3 com=m.state().com;
        for(int side=0;side<2;++side)if(contact[side])for(int corner=0;corner<4;++corner){
            V3 r=force_positions.row(4*side+corner).transpose()-com;M3 cross;
            cross<<0.,-r.z(),r.y(),r.z(),0.,-r.x(),-r.y(),r.x(),0.;
            moment.block<3,3>(0,nv+offset[side]+3*corner)=cross/M(0,0);
        }
        P.noalias()+=moment_weight*moment.transpose()*moment;
        gradient.noalias()-=moment_weight*moment.transpose()*momentum_rate;
    }
    if(upright_weight>0){
        auto upright=[&](int body,double weight,double kp,double kd){
            V3 point=m.body_position(body);Mat rotation=m.jacobian(body,point,true);
            V3 error=m.rotation(body).col(2).cross(V3::UnitZ());
            V3 reference=kp*error-kd*rotation*v-m.jacobian_dot(body,point,true)*v;
            Mat tilt=rotation.topRows(2);
            P.topLeftCorner(nv,nv).noalias()+=weight*tilt.transpose()*tilt;
            gradient.head(nv).noalias()-=weight*tilt.transpose()*reference.head<2>();
        };
        upright(m.torso(),upright_weight,100.,20.);
        upright(m.body_id("pelvis"),upright_weight*(25./144.),60.,15.);
    }
    A.block(row,0,nu,nx)=motor;lo.segment(row,nu)=actuator_limits_.col(0)-motor_bias;hi.segment(row,nu)=actuator_limits_.col(1)-motor_bias;row+=nu;
    Mat joint=Mat::Zero(nu,nv);for(int i=0;i<nu;++i)joint(i,m.velocity_indices()[i])=1.;
    Vec q=m.joint_positions(),dq=m.joint_velocities();Mat limits=m.limits();double horizon=(damper>0||preview>0)?dt_:.1;
    A.block(row,0,nu,nv)=joint;lo.segment(row,nu)=2*(limits.col(0)-q-horizon*dq)/(horizon*horizon);
    hi.segment(row,nu)=2*(limits.col(1)-q-horizon*dq)/(horizon*horizon);row+=nu;
    A.block(row,0,nu,nv)=joint;lo.segment(row,nu)=(-Vec::Constant(nu,20.)-dq)/horizon;hi.segment(row,nu)=(Vec::Constant(nu,20.)-dq)/horizon;row+=nu;
    if(preview>0){
        if(2*preview_margin>=(limits.col(1)-limits.col(0)).minCoeff())throw std::invalid_argument("joint preview reserve");
        // Preview only the stop approached by the current velocity. Bounding
        // the opposite stop under the same constant acceleration can forbid
        // immediate braking, although acceleration is replanned next tick.
        // Both exact next-step physical bounds above remain hard.
        A.block(row,0,nu,nv)=joint;
        lo.segment(row,nu)=2*(limits.col(0).array()+preview_margin-q.array()-preview*dq.array()).matrix()/(preview*preview);
        hi.segment(row,nu)=2*(limits.col(1).array()-preview_margin-q.array()-preview*dq.array()).matrix()/(preview*preview);row+=nu;
        for(int i=0;i<nu;++i){if(dq[i]>0)lo[row-nu+i]=-1e20;else if(dq[i]<0)hi[row-nu+i]=1e20;}
    }
    if(damper>0){
        // A conservative speed damper is a finite-cost preference, with
        // explicit rad/s slack for unavoidable post-impact violations. Actual
        // position/speed/torque/friction constraints above remain hard.
        double scale=dt_+.5*damper*dt_*dt_;int slack=nv+nf;
        A.block(row,0,nu,nv)=scale*joint;A.block(row,slack,nu,nu)=Mat::Identity(nu,nu);
        lo.segment(row,nu)=-damper*(q-limits.col(0))-(1+damper*dt_)*dq;row+=nu;
        A.block(row,0,nu,nv)=scale*joint;A.block(row,slack,nu,nu)=-Mat::Identity(nu,nu);
        hi.segment(row,nu)=damper*(limits.col(1)-q)-(1+damper*dt_)*dq;row+=nu;
        A.block(row,slack,nu,nu)=Mat::Identity(nu,nu);lo.segment(row,nu).setZero();row+=nu;
        // Operating-range braking must outrank matching a learned drive's
        // torque. Slack still admits unavoidable post-impact transients while
        // physical position, speed and torque remain hard constraints.
        P.block(slack,slack,nu,nu).diagonal().array()+=100000.;
    }
    for(int side=0;side<2;++side)if(contact[side]){
        Vec sum=Vec::Zero(nx);
        for(int corner=0;corner<4;++corner){int col=nv+offset[side]+3*corner;sum[col+2]=1.;
            A(row,col+2)=1.;lo[row]=0;hi[row]=enabled[side][corner]?600.:0.;++row;
            for(int axis=0;axis<2;++axis)for(double sign:{-1.,1.}){A(row,col+axis)=sign;A(row,col+2)=-.5/std::sqrt(2.);hi[row]=0;++row;}
        }
        A.row(row)=sum.transpose();lo[row]=0.;hi[row]=1200.;++row;
        P.noalias()+=1e-3*sum*sum.transpose();gradient.noalias()-=1e-3*load[side]*sum;
    }
    A.block(row,0,separation.rows(),nv)=separation.leftCols(nv);lo.segment(row,separation.rows())=separation.col(nv);row+=separation.rows();
    if(row!=nc)throw std::logic_error("policy WBC dimensions");
    WbcResult out;out.qp=solver_.solve(P,gradient,A,lo,hi,1e-5,.02);out.torque=Vec::Zero(nu);out.acceleration=Vec::Zero(nv);out.forces.setZero();
    out.force_positions=force_positions;
    if(!out.qp.valid){
        failed_problem_=std::make_shared<QpProblem>();auto& problem=*failed_problem_;
        problem.hessian=P;problem.gradient=gradient;problem.constraints=A;problem.lower=lo;problem.upper=hi;
        problem.row_groups.reserve(nc);
        auto label=[&](const std::string& name,int count){for(int i=0;i<count;++i)problem.row_groups.push_back(name);};
        label("floating_dynamics",6);label(hard_translation?"contact_point_acceleration":"contact_normal_acceleration",(hard_translation?3:1)*active);
        label("actuator_torque",nu);label("joint_position",nu);label("joint_velocity",nu);
        if(preview>0)label("joint_position_preview",nu);
        if(damper>0){label("soft_velocity_damper_lower",nu);label("soft_velocity_damper_upper",nu);label("damper_nonnegative_slack",nu);}
        for(int side=0;side<2;++side)if(contact[side]){label("foot_"+std::to_string(side)+"_point_friction",20);label("foot_"+std::to_string(side)+"_total_force",1);}
        label("self_separation",separation.rows());
    }else failed_problem_.reset();
    out.velocity_damper_slack=Vec::Zero(ns);
    if(out.qp.valid){out.torque=motor*out.qp.x+motor_bias;out.acceleration=out.qp.x.head(nv);
        if(ns)out.velocity_damper_slack=out.qp.x.tail(ns);
        for(int side=0;side<2;++side)if(contact[side])for(int c=0;c<4;++c)out.forces.row(4*side+c)=out.qp.x.segment<3>(nv+offset[side]+3*c);
        out.dynamics_residual=(A.topRows(6)*out.qp.x-lo.head(6)).lpNorm<Eigen::Infinity>();}
    return out;
}
}
