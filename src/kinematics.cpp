#include "visual/control.hpp"
#include <Eigen/Cholesky>
#include <algorithm>
#include <stdexcept>
namespace visual {
FootIkResult RigidModel::foot_ik(int side,const V3& target,const M3& desired)const{
    if(side<0||side>1||!target.allFinite()||!desired.allFinite()||(desired.transpose()*desired-M3::Identity()).norm()>1e-6||std::abs(desired.determinant()-1.)>1e-6)
        throw std::invalid_argument("foot IK target schema");
    std::unique_ptr<mjData,decltype(&mj_deleteData)> work(mj_makeData(model_),mj_deleteData);
    if(!work)throw std::bad_alloc();mj_copyData(work.get(),model_,data_);
    std::vector<int> leg;std::string prefix=side?"right_":"left_";
    for(int i=0;i<nu();++i)if(names[i].find(prefix)==0&&
        (names[i].find("hip_")!=std::string::npos||names[i].find("knee_")!=std::string::npos||names[i].find("ankle_")!=std::string::npos))leg.push_back(i);
    if(leg.size()!=6)throw std::logic_error("G1 leg IK joint set");
    auto* d=work.get();int body=feet_[side];FootIkResult out;const Vec original=joint_positions();
    auto error=[&](V3& point,V3& linear,V3& angular){
        mj_kinematics(model_,d);mj_comPos(model_,d);
        M3 R=Eigen::Map<const Eigen::Matrix<double,3,3,Eigen::RowMajor>>(d->xmat+9*body);
        point=Eigen::Map<const V3>(d->xpos+3*body)+R*V3(.035,0,-.035);
        linear=target-point;Eigen::AngleAxisd rotation(desired*R.transpose());angular=rotation.angle()*rotation.axis();
        return linear.squaredNorm()+.04*angular.squaredNorm();
    };
    FootIkResult best;double best_merit=1e20;int total_iterations=0;
    // A nearly straight knee can select the backward-bending local branch.
    // Retry bounded, bent-knee seeds only inside this private FK workspace.
    for(int attempt=0;attempt<3;++attempt){
        mj_copyData(work.get(),model_,data_);
        if(attempt){double bend=attempt==1?.6:1.;
            for(int i:leg){int joint=joints_[i];double seed=original[i];
                if(names[i].find("hip_pitch")!=std::string::npos)seed=-.5*bend;
                if(names[i].find("knee_")!=std::string::npos)seed=bend;
                if(names[i].find("ankle_pitch")!=std::string::npos)seed=-.5*bend;
                d->qpos[qi_[i]]=std::clamp(seed,model_->jnt_range[2*joint]+.005,model_->jnt_range[2*joint+1]-.005);
            }
        }
        ActiveSetQp bounded_step;
        for(int iteration=0;iteration<100;++iteration){
            ++total_iterations;V3 point,linear,angular;double merit=error(point,linear,angular);
            if(linear.norm()<.003&&angular.norm()<.025)break;
            Eigen::Matrix<double,3,Eigen::Dynamic,Eigen::RowMajor> jp(3,nv()),jr(3,nv());
            mj_jac(model_,d,jp.data(),jr.data(),point.data(),body);
            Mat J(6,6);Vec rhs(6),angles(6),lower(6),upper(6);rhs<<linear,.2*angular;
            for(int j=0;j<6;++j){int i=leg[j],joint=joints_[i];
                J.col(j).head<3>()=jp.col(vi_[i]);J.col(j).tail<3>()=.2*jr.col(vi_[i]);
                angles[j]=d->qpos[qi_[i]];
                lower[j]=std::max(-.12,model_->jnt_range[2*joint]+.005-angles[j]);
                upper[j]=std::min(.12,model_->jnt_range[2*joint+1]-.005-angles[j]);
            }
            if((lower.array()>upper.array()).any())break;
            QpResult local=bounded_step.solve(J.transpose()*J+Mat::Identity(6,6)*1e-5,-J.transpose()*rhs,
                Mat::Identity(6,6),lower,upper,1e-8,.02);
            if(!local.valid)break;
            bool accepted=false;
            for(double scale:{1.,.5,.25,.125,.0625}){
                for(int j=0;j<6;++j)d->qpos[qi_[leg[j]]]=angles[j]+scale*local.x[j];
                V3 p,e,a;double trial=error(p,e,a);
                if(trial<merit-1e-12){accepted=true;break;}
            }
            if(!accepted){
                for(int j=0;j<6;++j)d->qpos[qi_[leg[j]]]=angles[j];
                break;
            }
        }
        V3 point,linear,angular;double merit=error(point,linear,angular);
        out.position_error=linear.norm();out.rotation_error=angular.norm();
        out.base_position=Eigen::Map<const V3>(d->qpos);
        out.pelvis=Eigen::Map<const Eigen::Matrix<double,3,3,Eigen::RowMajor>>(d->xmat+9*pelvis_);
        out.torso=Eigen::Map<const Eigen::Matrix<double,3,3,Eigen::RowMajor>>(d->xmat+9*torso_);
        out.joints=original;out.minimum_margin=1e20;
        for(int i:leg){out.joints[i]=d->qpos[qi_[i]];int joint=joints_[i];
            out.minimum_margin=std::min(out.minimum_margin,std::min(out.joints[i]-model_->jnt_range[2*joint],model_->jnt_range[2*joint+1]-out.joints[i]));}
        out.valid=out.position_error<.004&&out.rotation_error<.035&&out.minimum_margin>.0049;
        if((out.valid&&!best.valid)||(out.valid&&best.valid&&out.minimum_margin>best.minimum_margin)
            ||(!out.valid&&!best.valid&&merit<best_merit)){best=out;best_merit=merit;}
        if(best.valid&&best.minimum_margin>.04)break;
    }
    best.iterations=total_iterations;return best;
}
FootIkResult RigidModel::stance_ik(const V3& target_com,const Eigen::Matrix<double,2,3>& feet,
                                  const std::vector<M3>& rotations,const M3& pelvis)const{
    auto proper=[](const M3& R){return R.allFinite()&&(R.transpose()*R-M3::Identity()).norm()<1e-6&&std::abs(R.determinant()-1.)<1e-6;};
    if(!target_com.allFinite()||!feet.allFinite()||rotations.size()!=2||!proper(pelvis)||pelvis.col(0).head<2>().norm()<1e-6)
        throw std::invalid_argument("double support IK schema");
    for(const auto& R:rotations)if(!proper(R))throw std::invalid_argument("double support foot rotation");
    std::unique_ptr<mjData,decltype(&mj_deleteData)> work(mj_makeData(model_),mj_deleteData);
    if(!work)throw std::bad_alloc();mj_copyData(work.get(),model_,data_);auto* d=work.get();
    std::vector<int> leg;std::vector<int> columns{0,1,2,3,4,5};
    for(int i=0;i<nu();++i)if(names[i].find("hip_")!=std::string::npos||names[i].find("knee_")!=std::string::npos||names[i].find("ankle_")!=std::string::npos
        ||names[i]=="waist_roll_joint"||names[i]=="waist_pitch_joint"||names[i]=="waist_yaw_joint"){leg.push_back(i);columns.push_back(vi_[i]);}
    if(leg.size()!=15)throw std::logic_error("double support leg/waist joint set");
    FootIkResult out;Mat jac=Mat::Zero(21,nv());Vec rhs(21);ActiveSetQp bounded_step;
    auto orientation=[&](int body,const M3& target){
        M3 current=Eigen::Map<const Eigen::Matrix<double,3,3,Eigen::RowMajor>>(d->xmat+9*body);
        Eigen::AngleAxisd error(target*current.transpose());return V3(error.angle()*error.axis());};
    auto evaluate=[&](){
        mj_kinematics(model_,d);mj_comPos(model_,d);int row=3;
        Eigen::Matrix<double,3,Eigen::Dynamic,Eigen::RowMajor> jc(3,nv());mj_jacSubtreeCom(model_,d,jc.data(),pelvis_);
        V3 com=Eigen::Map<const V3>(d->subtree_com+3*pelvis_);rhs.head<3>()=target_com-com;jac.topRows(3)=jc;
        out.position_error=(target_com-com).norm();out.rotation_error=0.;
        for(int side=0;side<2;++side){int body=feet_[side];
            M3 R=Eigen::Map<const Eigen::Matrix<double,3,3,Eigen::RowMajor>>(d->xmat+9*body);
            V3 point=Eigen::Map<const V3>(d->xpos+3*body)+R*V3(.035,0,-.035);
            Eigen::Matrix<double,3,Eigen::Dynamic,Eigen::RowMajor> jp(3,nv()),jr(3,nv());mj_jac(model_,d,jp.data(),jr.data(),point.data(),body);
            V3 e=feet.row(side).transpose()-point,a=orientation(body,rotations[side]);
            rhs.segment<3>(row)=2*e;jac.middleRows(row,3)=2*jp;row+=3;
            rhs.segment<3>(row)=.25*a;jac.middleRows(row,3)=.25*jr;row+=3;
            out.position_error=std::max(out.position_error,e.norm());out.rotation_error=std::max(out.rotation_error,a.norm());
        }
        // A soft roll/pitch prior prevents the unconstrained free pelvis from
        // accumulating tilt while a leg column is blocked at its joint stop.
        V3 a=orientation(pelvis_,pelvis),weight(.005,.005,.2);
        rhs.segment<3>(15)=weight.asDiagonal()*a;
        Eigen::Matrix<double,3,Eigen::Dynamic,Eigen::RowMajor> jp(3,nv()),jr(3,nv());mj_jac(model_,d,jp.data(),jr.data(),d->xpos+3*pelvis_,pelvis_);jac.middleRows(15,3)=weight.asDiagonal()*jr;
        V3 x=pelvis.col(0);x.z()=0.;x.normalize();M3 upright;upright.col(0)=x;upright.col(1)=V3::UnitZ().cross(x);upright.col(2)=V3::UnitZ();
        V3 upper=orientation(torso_,upright);rhs.tail<3>()=.2*upper;
        mj_jac(model_,d,jp.data(),jr.data(),d->xpos+3*torso_,torso_);jac.bottomRows(3)=.2*jr;
    };
    for(int iteration=0;iteration<160;++iteration){
        evaluate();
        out.iterations=iteration+1;if(out.position_error<.002&&out.rotation_error<.015)break;
        Mat J(21,columns.size());for(std::size_t i=0;i<columns.size();++i)J.col(i)=jac.col(columns[i]);
        // Solve the bounded local least-squares problem itself. Deleting a
        // saturated column or clipping an unconstrained update does not solve
        // this problem and can stop at a nonstationary feasible configuration.
        int count=int(columns.size());Vec lower=Vec::Constant(count,-.12),upper=Vec::Constant(count,.12);
        lower.head<3>().setConstant(-.02);upper.head<3>().setConstant(.02);
        for(std::size_t k=0;k<leg.size();++k){int i=leg[k],j=joints_[i];double q=d->qpos[qi_[i]];
            lower[6+k]=std::max(lower[6+k],model_->jnt_range[2*j]+.01-q);
            upper[6+k]=std::min(upper[6+k],model_->jnt_range[2*j+1]-.01-q);
        }
        if((lower.array()>upper.array()).any())break;
        Mat hessian=J.transpose()*J+Mat::Identity(count,count)*1e-6;
        QpResult local=bounded_step.solve(hessian,-J.transpose()*rhs,Mat::Identity(count,count),lower,upper,1e-7,.02);
        if(!local.valid)break;
        Vec step=local.x;
        Vec full=Vec::Zero(nv());for(std::size_t i=0;i<columns.size();++i)full[columns[i]]=step[i];
        for(int i=0;i<3;++i)full[i]=std::clamp(full[i],-.02,.02);
        Vec previous=Eigen::Map<const Vec>(d->qpos,model_->nq);double cost=rhs.squaredNorm();bool accepted=false;
        for(double scale=1.;scale>=.03125;scale*=.5){
            Eigen::Map<Vec>(d->qpos,model_->nq)=previous;
            mj_integratePos(model_,d->qpos,full.data(),scale);
            for(int i:leg){int j=joints_[i];d->qpos[qi_[i]]=std::clamp(d->qpos[qi_[i]],model_->jnt_range[2*j]+.01,model_->jnt_range[2*j+1]-.01);}
            evaluate();if(rhs.squaredNorm()<cost){accepted=true;break;}
        }
        if(!accepted){Eigen::Map<Vec>(d->qpos,model_->nq)=previous;break;}
    }
    // Report the final returned configuration, including the last integration
    // (or line-search rollback), rather than the preceding iteration's FK.
    evaluate();
    out.base_position=Eigen::Map<const V3>(d->qpos);
    out.joints=joint_positions();out.minimum_margin=1e20;
    for(int i:leg){int j=joints_[i];out.joints[i]=d->qpos[qi_[i]];out.minimum_margin=std::min(out.minimum_margin,std::min(out.joints[i]-model_->jnt_range[2*j],model_->jnt_range[2*j+1]-out.joints[i]));}
    out.valid=out.position_error<.004&&out.rotation_error<.025;
    out.torso=Eigen::Map<const Eigen::Matrix<double,3,3,Eigen::RowMajor>>(d->xmat+9*torso_);
    out.pelvis=Eigen::Map<const Eigen::Matrix<double,3,3,Eigen::RowMajor>>(d->xmat+9*pelvis_);
    out.valid=out.valid&&out.torso(2,2)>std::cos(.25)&&Eigen::AngleAxisd(out.pelvis*pelvis.transpose()).angle()<.18;
    return out;
}
}
