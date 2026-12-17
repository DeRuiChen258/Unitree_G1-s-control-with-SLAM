#include "visual/control.hpp"
#include <osqp.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
namespace visual {
static void require(bool c,const char* s){if(!c)throw std::invalid_argument(s);}
static M3 skew(const V3& v){M3 s;s<<0,-v.z(),v.y(),v.z(),0,-v.x(),-v.y(),v.x(),0;return s;}
static Eigen::Quaterniond quaternion(const Eigen::Vector4d& wxyz){
    require(wxyz.allFinite()&&std::abs(wxyz.norm()-1)<1e-3,"quaternion must be unit WXYZ");
    return Eigen::Quaterniond(wxyz[0],wxyz[1],wxyz[2],wxyz[3]).normalized();
}
struct DenseQp::Impl {
    OSQPSolver* solver=nullptr;int n=0,m=0;std::vector<double> px,ax;std::vector<int> pi,pp,ai,ap;
    ~Impl(){if(solver)osqp_cleanup(solver);}
};
DenseQp::DenseQp():impl_(new Impl){}DenseQp::~DenseQp()=default;
void DenseQp::reset(){impl_.reset(new Impl);}
QpResult DenseQp::solve(const Mat& P,const Vec& q,const Mat& A,const Vec& l,const Vec& u,double tol,double limit){
    require(P.rows()==P.cols()&&P.rows()==q.size()&&A.cols()==P.rows()&&A.rows()==l.size()&&l.size()==u.size(),"QP dimensions");
    require(P.allFinite()&&q.allFinite()&&A.allFinite()&&tol>0&&limit>0,"QP finite objective");
    require((l.array()<=u.array()).all()&&!l.array().isNaN().any()&&!u.array().isNaN().any(),"QP bounds");
    auto start=std::chrono::steady_clock::now();auto& p=*impl_;int n=int(q.size()),m=int(l.size());
    Vec lower=l.cwiseMax(-OSQP_INFTY),upper=u.cwiseMin(OSQP_INFTY);
    if(p.n!=n||p.m!=m){
        if(p.solver){osqp_cleanup(p.solver);p.solver=nullptr;}p.n=n;p.m=m;
        p.px.resize(n*(n+1)/2);p.pi.resize(p.px.size());p.pp.resize(n+1);
        p.ax.resize(n*m);p.ai.resize(n*m);p.ap.resize(n+1);
        int k=0;
        for(int j=0;j<n;++j){p.pp[j]=k;for(int i=0;i<=j;++i)p.pi[k++]=i;p.ap[j]=j*m;
            for(int i=0;i<m;++i)p.ai[j*m+i]=i;}
        p.pp[n]=k;p.ap[n]=n*m;
    }
    int k=0;for(int j=0;j<n;++j){for(int i=0;i<=j;++i)p.px[k++]=P(i,j);for(int i=0;i<m;++i)p.ax[j*m+i]=A(i,j);}
    int error=0;
    if(!p.solver){
        OSQPCscMatrix pm,am;OSQPCscMatrix_set_data(&pm,n,n,int(p.px.size()),p.px.data(),p.pi.data(),p.pp.data());
        OSQPCscMatrix_set_data(&am,m,n,int(p.ax.size()),p.ax.data(),p.ai.data(),p.ap.data());
        OSQPSettings settings;osqp_set_default_settings(&settings);settings.verbose=0;settings.eps_abs=tol;settings.eps_rel=tol;
        settings.max_iter=5000;settings.polishing=0;settings.time_limit=limit;settings.warm_starting=1;
        settings.adaptive_rho_interval=25;settings.check_termination=10;
        error=osqp_setup(&p.solver,&pm,q.data(),&am,lower.data(),upper.data(),m,n,&settings);
    }else{
        error=osqp_update_data_mat(p.solver,p.px.data(),nullptr,int(p.px.size()),p.ax.data(),nullptr,int(p.ax.size()));
        if(!error)error=osqp_update_data_vec(p.solver,q.data(),lower.data(),upper.data());
    }
    QpResult out;
    if(error||!p.solver){out.status="SETUP_OR_UPDATE_FAILED";out.code=-error;return out;}
    error=osqp_solve(p.solver);auto info=p.solver->info;
    out.code=info->status_val;out.status=info->status;out.iterations=info->iter;out.primal=info->prim_res;
    out.dual=info->dual_res;out.objective=info->obj_val;
    out.wall_ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
    if(p.solver->solution&&p.solver->solution->x){
        out.x=Eigen::Map<Vec>(p.solver->solution->x,n);Vec residual=A*out.x;
        out.violation=std::max(0.,std::max((l-residual).maxCoeff(),(residual-u).maxCoeff()));
        out.valid=!error&&(out.code==OSQP_SOLVED||out.code==OSQP_SOLVED_INACCURATE)&&out.x.allFinite();
    }return out;
}
RigidModel::RigidModel(const std::string& file){
    char error[2048];model_=mj_loadXML(file.c_str(),nullptr,error,sizeof(error));
    if(!model_)throw std::runtime_error(error);
    data_=mj_makeData(model_);
    require(model_->nv==35&&model_->nu==29,"expected floating-base G1 29DOF model");
    for(int i=0;i<model_->nu;++i){int j=model_->actuator_trnid[2*i];joints_.push_back(j);
        qi_.push_back(model_->jnt_qposadr[j]);vi_.push_back(model_->jnt_dofadr[j]);names.emplace_back(mj_id2name(model_,mjOBJ_JOINT,j));}
    pelvis_=body_id("pelvis");torso_=body_id("torso_link");
    feet_={body_id("left_ankle_roll_link"),body_id("right_ankle_roll_link")};mj_forward(model_,data_);
    auto arm=[](const std::string& s){return s.find("wrist")!=std::string::npos||s.find("elbow")!=std::string::npos||s.find("shoulder_yaw")!=std::string::npos;};
    auto leg=[](const std::string& s){return s.find("hip")!=std::string::npos||s.find("knee")!=std::string::npos||s.find("ankle")!=std::string::npos;};
    auto selected=[&](int g){
        if(model_->geom_group[g]==0)return true;
        int mesh=model_->geom_dataid[g];const char* n=mesh>=0&&model_->geom_type[g]==mjGEOM_MESH?mj_id2name(model_,mjOBJ_MESH,mesh):nullptr;
        return n&&std::string(n).find("rubber_hand")!=std::string::npos;
    };
    for(int a=0;a<model_->ngeom;++a)for(int b=a+1;b<model_->ngeom;++b){
        int ba=model_->geom_bodyid[a],bb=model_->geom_bodyid[b];
        if(!ba||!bb||ba==bb||!selected(a)||!selected(b))continue;
        std::string na=mj_id2name(model_,mjOBJ_BODY,ba),nb=mj_id2name(model_,mjOBJ_BODY,bb);
        bool trunk_a=ba==pelvis_||ba==torso_,trunk_b=bb==pelvis_||bb==torso_;
        bool relevant=(arm(na)&&(leg(nb)||trunk_b))||(arm(nb)&&(leg(na)||trunk_a))
            ||(arm(na)&&arm(nb)&&na.substr(0,4)!=nb.substr(0,4))
            ||(leg(na)&&leg(nb)&&na.substr(0,4)!=nb.substr(0,4));
        if(!relevant)continue;
        // Adjacent CAD surfaces are joined by design; preserve that filtering.
        bool adjacent=false;
        for(int aa=ba,da=0;aa&&da<=2;aa=model_->body_parentid[aa],++da)
            for(int ab=bb,db=0;ab&&db+da<=2;ab=model_->body_parentid[ab],++db)
                if(aa==ab)adjacent=true;
        if(!adjacent)separation_pairs_.emplace_back(a,b);
    }
}
RigidModel::~RigidModel(){if(data_)mj_deleteData(data_);if(model_)mj_deleteModel(model_);}
void RigidModel::update(const V3& pos,const Eigen::Vector4d& quat,const V3& vel,const V3& omega,const Vec& q,const Vec& dq){
    require(q.size()==nu()&&dq.size()==nu()&&q.allFinite()&&dq.allFinite()&&pos.allFinite()&&vel.allFinite()&&omega.allFinite(),"model input");
    quaternion(quat);for(int i=0;i<3;++i){data_->qpos[i]=pos[i];data_->qvel[i]=vel[i];data_->qvel[i+3]=omega[i];}
    for(int i=0;i<4;++i)data_->qpos[i+3]=quat[i];
    for(int i=0;i<nu();++i){data_->qpos[qi_[i]]=q[i];data_->qvel[vi_[i]]=dq[i];}
    // This private workspace supplies own-robot FK, inertia and bias. It has
    // no scene/contact observation and must not run collision/constraint
    // construction on every encoder update. Self-separation explicitly queries
    // the selected CAD pairs after these geometry transforms are updated.
    mj_kinematics(model_,data_);mj_comPos(model_,data_);
    mj_tendon(model_,data_);mj_transmission(model_,data_);
    mj_crb(model_,data_);mj_factorM(model_,data_);mj_fwdVelocity(model_,data_);
}
int RigidModel::body_id(const std::string& name)const{int i=mj_name2id(model_,mjOBJ_BODY,name.c_str());require(i>=0,"unknown body");return i;}
M3 RigidModel::rotation(int body)const{return Eigen::Map<const Eigen::Matrix<double,3,3,Eigen::RowMajor>>(data_->xmat+9*body);}
V3 RigidModel::body_position(int body)const{return Eigen::Map<const V3>(data_->xpos+3*body);}
Mat RigidModel::jacobian(int body,const V3& point,bool angular)const{
    Eigen::Matrix<double,3,Eigen::Dynamic,Eigen::RowMajor> p(3,nv()),r(3,nv());
    mj_jac(model_,data_,p.data(),r.data(),point.data(),body);return angular?Mat(r):Mat(p);
}
Mat RigidModel::jacobian_dot(int body,const V3& point,bool angular)const{
    Eigen::Matrix<double,3,Eigen::Dynamic,Eigen::RowMajor> p(3,nv()),r(3,nv());
    mj_jacDot(model_,data_,p.data(),r.data(),point.data(),body);return angular?Mat(r):Mat(p);
}
Mat RigidModel::com_jacobian()const{
    Eigen::Matrix<double,3,Eigen::Dynamic,Eigen::RowMajor> p(3,nv());mj_jacSubtreeCom(model_,data_,p.data(),pelvis_);return p;
}
Mat RigidModel::mass_matrix()const{
    Eigen::Matrix<double,Eigen::Dynamic,Eigen::Dynamic,Eigen::RowMajor> m(nv(),nv());mj_fullM(model_,data_,m.data());return m;
}
Vec RigidModel::bias()const{return Eigen::Map<const Vec>(data_->qfrc_bias,nv())-Eigen::Map<const Vec>(data_->qfrc_passive,nv());}
Vec RigidModel::generalized_velocity()const{return Eigen::Map<const Vec>(data_->qvel,nv());}
Mat RigidModel::self_separation(double clearance,double horizon,bool broad_phase)const{
    require(clearance>=0&&horizon>0,"self separation policy");
    Mat out=Mat::Zero(separation_pairs_.size(),nv()+2);Vec v=generalized_velocity();
    for(std::size_t i=0;i<separation_pairs_.size();++i){
        auto [a,b]=separation_pairs_[i];mjtNum points[6]={};
        double cutoff=5.;
        if(broad_phase){
            // Bound the closing speed of ANY two material points by centre
            // relative translation plus each geom's angular speed*radius.
            // Thus d >= .12+horizon*speed_bound cannot activate either of
            // the existing current/linear-predicted proximity conditions.
            mjtNum av[6],bv[6];mj_objectVelocity(model_,data_,mjOBJ_GEOM,a,av,0);mj_objectVelocity(model_,data_,mjOBJ_GEOM,b,bv,0);
            double speed_bound=(Eigen::Map<const V3>(av+3)-Eigen::Map<const V3>(bv+3)).norm()
                +Eigen::Map<const V3>(av).norm()*model_->geom_rbound[a]
                +Eigen::Map<const V3>(bv).norm()*model_->geom_rbound[b];
            cutoff=.120001+horizon*speed_bound;
        }
        double d=mj_geomDistance(model_,data_,a,b,cutoff,points);
        if(broad_phase&&d>=cutoff-1e-9){out(i,nv())=-OSQP_INFTY;out(i,nv()+1)=d;continue;}
        V3 pa=Eigen::Map<V3>(points),pb=Eigen::Map<V3>(points+3),normal=pb-pa;
        if(normal.norm()<1e-9){out(i,nv())=-OSQP_INFTY;out(i,nv()+1)=d;continue;}
        normal.normalize();if(d<0)normal=-normal;
        int ba=model_->geom_bodyid[a],bb=model_->geom_bodyid[b];
        Mat J=normal.transpose()*(jacobian(bb,pb)-jacobian(ba,pa));
        double speed=(J*v)[0];
        if(d>.12&&d+horizon*speed>.12){out(i,nv())=-OSQP_INFTY;out(i,nv()+1)=d;continue;}
        double drift=normal.dot((jacobian_dot(bb,pb)-jacobian_dot(ba,pa))*v);
        out.row(i).head(nv())=J;
        double endpoint=2*(clearance-d-horizon*speed)/(horizon*horizon);
        double barrier=-30*speed-225*(d-clearance);
        out(i,nv())=std::max(endpoint,barrier)-drift;
        out(i,nv()+1)=d;
    }return out;
}
Mat RigidModel::self_geometry_boxes()const{
    Mat out(model_->ngeom,15);int count=0;
    for(int i=0;i<model_->ngeom;++i){
        if(model_->geom_bodyid[i]==0)continue;
        M3 R=Eigen::Map<const Eigen::Matrix<double,3,3,Eigen::RowMajor>>(data_->geom_xmat+9*i);
        V3 center=Eigen::Map<const V3>(data_->geom_xpos+3*i)+R*Eigen::Map<const V3>(model_->geom_aabb+6*i);
        out.block<1,3>(count,0)=center.transpose();
        for(int r=0;r<3;++r)for(int c=0;c<3;++c)out(count,3+3*r+c)=R(r,c);
        out.block<1,3>(count,12)=Eigen::Map<const V3>(model_->geom_aabb+6*i+3).transpose().array()+.006;
        ++count;
    }
    out.conservativeResize(count,15);return out;
}
Mat RigidModel::self_collision_spheres()const{
    std::vector<Eigen::Vector4d> spheres;
    for(int i=0;i<model_->ngeom;++i){
        if(model_->geom_bodyid[i]==0)continue; // Both visual and collision CAD belong to the robot.
        Eigen::Vector4d s;s.head<3>()=Eigen::Map<const V3>(data_->geom_xpos+3*i);s[3]=model_->geom_rbound[i]*1.03+.008;
        spheres.push_back(s);
    }
    Mat out(spheres.size(),4);for(std::size_t i=0;i<spheres.size();++i)out.row(i)=spheres[i];return out;
}
Vec RigidModel::joint_positions()const{Vec q(nu());for(int i=0;i<nu();++i)q[i]=data_->qpos[qi_[i]];return q;}
Vec RigidModel::joint_velocities()const{Vec q(nu());for(int i=0;i<nu();++i)q[i]=data_->qvel[vi_[i]];return q;}
Mat RigidModel::limits()const{Mat l(nu(),2);for(int i=0;i<nu();++i)l.row(i)<<model_->jnt_range[2*joints_[i]],model_->jnt_range[2*joints_[i]+1];return l;}
Mat RigidModel::motor_limits()const{Mat l(nu(),2);for(int i=0;i<nu();++i)l.row(i)<<model_->actuator_ctrlrange[2*i],model_->actuator_ctrlrange[2*i+1];return l;}
Mat RigidModel::sole_candidates(int side,const V3& up)const{
    require(side>=0&&side<2&&up.allFinite()&&std::abs(up.norm()-1)<1e-3,"sole normal/side");
    std::vector<V3> points;
    for(int geom=0;geom<model_->ngeom;++geom)if(model_->geom_bodyid[geom]==feet_[side]&&(model_->geom_contype[geom]||model_->geom_conaffinity[geom])){
        V3 center=Eigen::Map<const V3>(data_->geom_xpos+3*geom),size=Eigen::Map<const V3>(model_->geom_size+3*geom);
        M3 rotation=Eigen::Map<const Eigen::Matrix<double,3,3,Eigen::RowMajor>>(data_->geom_xmat+9*geom);
        if(model_->geom_type[geom]==mjGEOM_SPHERE)points.push_back(center-size.x()*up);
        else if(model_->geom_type[geom]==mjGEOM_BOX){for(double x:{-1.,1.})for(double y:{-1.,1.})for(double z:{-1.,1.})points.push_back(center+rotation*V3(x*size.x(),y*size.y(),z*size.z()));}
        else throw std::invalid_argument("Unreviewed CAD sole primitive");
    }
    require(!points.empty()&&points.size()<31,"CAD sole candidate count");
    Mat out(points.size(),3);for(std::size_t i=0;i<points.size();++i)out.row(i)=points[i].transpose();return out;
}
Mat RigidModel::sole_force_points(int side,int mask)const{
    Mat candidates=sole_candidates(side);double bottom=candidates.col(2).minCoeff();std::vector<V3> patch;
    require(mask>=0&&mask<(1<<candidates.rows()),"WBC observed CAD support mask");
    for(int c=0;c<candidates.rows();++c)if(mask?(mask&(1<<c)):(candidates(c,2)<bottom+.00075))patch.push_back(candidates.row(c).transpose());
    Mat points(4,3);for(int c=0;c<4;++c)points.row(c)=patch[c%patch.size()].transpose();return points;
}
ContactKinematics RigidModel::contact_kinematics(const M3& R,const Eigen::Vector2i& requested)const{
    require(R.allFinite()&&(R.transpose()*R-M3::Identity()).norm()<1e-3,"contact orientation estimate");
    require(body_position(pelvis_).norm()<1e-8&&(rotation(pelvis_)-M3::Identity()).norm()<1e-8,"contact FK requires body-frame model");
    ContactKinematics out;Vec v=generalized_velocity();
    for(int side=0;side<2;++side){
        Mat corners=sole_candidates(side,R.transpose()*V3::UnitZ());double low=INFINITY;
        require(requested[side]>=0&&requested[side]<(1<<corners.rows()),"observed contact patch mask");
        for(int c=0;c<corners.rows();++c)low=std::min(low,(R*corners.row(c).transpose()).z());
        V3 point=V3::Zero();int count=0,mask=0;
        for(int c=0;c<corners.rows();++c)if(requested[side]?(requested[side]&(1<<c)):((R*corners.row(c).transpose()).z()<low+.00075)){
            point+=corners.row(c).transpose();++count;mask|=1<<c;}
        point/=count;out.points.row(side)=point.transpose();out.velocity.row(side)=(jacobian(feet_[side],point)*v).transpose();out.modes[side]=mask;
        out.local_points.row(side)=(rotation(feet_[side]).transpose()*(point-body_position(feet_[side]))).transpose();
    }return out;
}
ModelState RigidModel::state()const{
    ModelState s;s.com=Eigen::Map<const V3>(data_->subtree_com+3*pelvis_);s.velocity=com_jacobian()*generalized_velocity();s.torso=rotation(torso_);
    s.mass=0;for(int i=0;i<model_->nbody;++i)s.mass+=model_->body_mass[i];
    for(int i=0;i<2;++i){auto r=rotation(feet_[i]);s.feet.row(i)=(body_position(feet_[i])+r*V3(.035,0,-.035)).transpose();s.foot_rotation.push_back(r);
        s.sole_points.push_back(sole_candidates(i));s.lowest_sole_height[i]=s.sole_points.back().col(2).minCoeff();}
    return s;
}
void StateEstimator::initialize(const V3& p,const Eigen::Vector4d& q,double t){
    require(p.allFinite()&&std::isfinite(t)&&t>=0,"estimator initial prior");
    state_=Estimate{};state_.position=p;state_.orientation=quaternion(q);state_.timestamp=t;state_.initialized=true;
    state_.covariance.block<3,3>(6,6)=M3::Identity()*1e-5;
    state_.covariance.block<3,3>(9,9)=M3::Identity()*1e-4;
    state_.covariance.block<3,3>(12,12)=M3::Identity()*1e-8;
    accel_bias_.setZero();gyro_bias_.setZero();
    touching_[0]=touching_[1]=false;
}
void StateEstimator::reset_contact(int side){require(side>=0&&side<2,"contact side");touching_[side]=false;}
void StateEstimator::shift_contact(int side,const V3& delta){require(side>=0&&side<2&&delta.allFinite(),"contact anchor displacement");if(touching_[side])anchors_[side]+=delta;}
Estimate StateEstimator::propagate(const V3& accel,const V3& gyro,double t){
    require(state_.initialized&&accel.allFinite()&&gyro.allFinite()&&t>state_.timestamp,"IMU monotonic finite input");
    double dt=t-state_.timestamp;require(dt<=.1,"IMU gap exceeds estimator horizon");
    V3 w=gyro-gyro_bias_;double angle=w.norm()*dt;
    Eigen::Quaterniond dq=angle>1e-12?Eigen::Quaterniond(Eigen::AngleAxisd(angle,w.normalized())):Eigen::Quaterniond::Identity();
    M3 R=state_.orientation.toRotationMatrix();V3 a=R*(accel-accel_bias_)+V3(0,0,-9.81);
    state_.position+=state_.velocity*dt+.5*a*dt*dt;state_.velocity+=a*dt;state_.orientation=(state_.orientation*dq).normalized();
    Eigen::Matrix<double,15,15> F=Eigen::Matrix<double,15,15>::Identity();
    F.block<3,3>(0,3)=M3::Identity()*dt;F.block<3,3>(3,6)=-R*skew(accel-accel_bias_)*dt;
    F.block<3,3>(3,9)=-R*dt;F.block<3,3>(6,12)=-M3::Identity()*dt;
    Eigen::Matrix<double,15,15> Q=Eigen::Matrix<double,15,15>::Identity()*dt*1e-5;
    Q.block<3,3>(6,6)=M3::Identity()*dt*1e-7;Q.block<3,3>(9,9)=M3::Identity()*dt*1e-7;
    Q.block<3,3>(12,12)=M3::Identity()*dt*1e-10;
    state_.covariance=F*state_.covariance*F.transpose()+Q;
    state_.timestamp=t;return state_;
}
Estimate StateEstimator::contact_update(const Eigen::Matrix<double,2,3>& feet,const Eigen::Matrix<double,2,3>& velocity,
                                         const Eigen::Vector2i& contact,const V3& omega){
    require(state_.initialized&&feet.allFinite()&&velocity.allFinite()&&omega.allFinite(),"contact estimator input");
    V3 pos=V3::Zero(),vel=V3::Zero();int count=0;M3 R=state_.orientation.toRotationMatrix();
    for(int i=0;i<2;++i){
        if(contact[i]){
            if(!touching_[i])anchors_[i]=state_.position+R*feet.row(i).transpose();
            pos+=anchors_[i]-R*feet.row(i).transpose();
            vel-=R*(omega.cross(feet.row(i).transpose())+velocity.row(i).transpose());++count;
        }touching_[i]=contact[i]!=0;
    }
    if(count){
        pos/=count;vel/=count;
        // Contact pseudo-measurements, with finite uncertainty rather than a state truth reset.
        Eigen::Matrix<double,6,15> H=Eigen::Matrix<double,6,15>::Zero();H.block<6,6>(0,0).setIdentity();
        Eigen::Matrix<double,6,6> noise=Eigen::Matrix<double,6,6>::Identity()*.0004;
        auto K=(state_.covariance*H.transpose()*(H*state_.covariance*H.transpose()+noise).inverse()).eval();
        // Rolling/slipping contact does not constitute an attitude sensor.
        // Keep attitude/gyro bias as nuisance states for this position/velocity
        // update; gyro propagation and visual rotation remain their sources.
        K.block<3,6>(6,0).setZero();K.block<3,6>(12,0).setZero();
        Eigen::Matrix<double,6,1> error;error<<pos-state_.position,vel-state_.velocity;
        Eigen::Matrix<double,15,1> correction=K*error;
        state_.position+=correction.head<3>();state_.velocity+=correction.segment<3>(3);
        V3 theta=correction.segment<3>(6);double angle=theta.norm();
        if(angle>1e-12)state_.orientation=(state_.orientation*Eigen::Quaterniond(Eigen::AngleAxisd(angle,theta/angle))).normalized();
        accel_bias_+=correction.segment<3>(9);gyro_bias_+=correction.segment<3>(12);
        auto I=Eigen::Matrix<double,15,15>::Identity();auto IKH=(I-K*H).eval();
        state_.covariance=IKH*state_.covariance*IKH.transpose()+K*noise*K.transpose();
    }return state_;
}
Estimate StateEstimator::vision_update(const V3& pos,const Eigen::Vector4d& q,double variance){
    require(state_.initialized&&pos.allFinite()&&variance>0&&std::isfinite(variance),"vision covariance");
    auto orientation=quaternion(q);Eigen::Quaterniond error=state_.orientation.conjugate()*orientation;
    V3 old_position=state_.position;M3 old_rotation=state_.orientation.toRotationMatrix();
    if(error.w()<0)error.coeffs()*=-1;
    Eigen::Matrix<double,6,15> H=Eigen::Matrix<double,6,15>::Zero();H.block<3,3>(0,0).setIdentity();H.block<3,3>(3,6).setIdentity();
    Eigen::Matrix<double,6,6> noise=Eigen::Matrix<double,6,6>::Identity()*variance;
    auto K=(state_.covariance*H.transpose()*(H*state_.covariance*H.transpose()+noise).inverse()).eval();
    Eigen::Matrix<double,6,1> residual;residual<<pos-state_.position,2*error.vec();
    Eigen::Matrix<double,15,1> dx=K*residual;state_.position+=dx.head<3>();state_.velocity+=dx.segment<3>(3);
    V3 theta=dx.segment<3>(6);double angle=theta.norm();
    if(angle>1e-12)state_.orientation=(state_.orientation*Eigen::Quaterniond(Eigen::AngleAxisd(angle,theta/angle))).normalized();
    accel_bias_+=dx.segment<3>(9);gyro_bias_+=dx.segment<3>(12);
    auto IKH=(Eigen::Matrix<double,15,15>::Identity()-K*H).eval();
    state_.covariance=IKH*state_.covariance*IKH.transpose()+K*noise*K.transpose();
    // Contact anchors are latent estimates in this odom frame. Carry the
    // visual correction into them; otherwise the next contact update erases
    // that correction and a second camera maps a different ground plane.
    M3 correction=state_.orientation.toRotationMatrix()*old_rotation.transpose();
    for(int i=0;i<2;++i)if(touching_[i])anchors_[i]=state_.position+correction*(anchors_[i]-old_position);
    return state_;
}
LipmMpc::LipmMpc(int n,double dt):horizon_(n),dt_(dt){require(n>=4&&n<=80&&dt>0&&dt<=.1,"MPC horizon");}
MpcResult LipmMpc::solve(const V3& pos,const V3& vel,const Mat& ref,const Mat& lo,const Mat& hi,const Vec& height,const Mat& faces){
    int n=horizon_;require(ref.rows()==n&&ref.cols()==3&&lo.rows()==n&&lo.cols()==2&&hi.rows()==n&&hi.cols()==2&&height.size()==n,"MPC input dimensions");
    require(pos.allFinite()&&vel.allFinite()&&ref.allFinite()&&height.allFinite()&&(height.array()>.25).all(),"MPC states/height");
    require(faces.cols()==3&&faces.allFinite(),"MPC support halfspaces");
    const int nx=6*n,nc=4*(n-1)+4+2*n+2+faces.rows()*(n+1);
    Mat P=Mat::Identity(nx,nx)*1e-7,A=Mat::Zero(nc,nx);Vec q=Vec::Zero(nx),l=Vec::Zero(nc),u=l;
    int row=0;
    for(int axis=0;axis<2;++axis){
        int b=axis*3*n;
        for(int k=0;k<n;++k){
            int pi=b+k,vi=b+n+k,ai=b+2*n+k;double h=height[k]/9.81;
            // Finite-horizon dynamic model and support-ZMP constrained objective.
            Eigen::VectorXd z=Vec::Zero(nx);z[pi]=1;z[ai]=-h;
            double target=std::clamp(ref(k,axis),lo(k,axis),hi(k,axis));
            P+=2*(z*z.transpose());q-=2*target*z;
            P(pi,pi)+=10.;q[pi]-=10.*ref(k,axis);
            P(vi,vi)+=.20;P(ai,ai)+=.002;
            if(k<n-1){A(row,pi+1)=1;A(row,pi)=-1;A(row,vi)=-dt_;A(row,ai)=-.5*dt_*dt_;++row;
                A(row,vi+1)=1;A(row,vi)=-1;A(row,ai)=-dt_;++row;}
        }
        A(row,b)=1;l[row]=u[row]=pos[axis];++row;
        A(row,b+n)=1;l[row]=u[row]=vel[axis];++row;
        for(int k=0;k<n;++k){A(row,b+k)=1;A(row,b+2*n+k)=-height[k]/9.81;l[row]=lo(k,axis);u[row]=hi(k,axis);++row;}
        // Terminal capture point must remain in the last support interval.
        A(row,b+n-1)=1;A(row,b+2*n-1)=std::sqrt(height[n-1]/9.81);
        l[row]=lo(n-1,axis);u[row]=hi(n-1,axis);++row;
        P(b+2*n-1,b+2*n-1)+=40.;
    }
    for(int f=0;f<faces.rows();++f){
        for(int k=0;k<n;++k){
            A(row,k)=faces(f,0);A(row,3*n+k)=faces(f,1);
            A(row,2*n+k)=-faces(f,0)*height[k]/9.81;A(row,5*n+k)=-faces(f,1)*height[k]/9.81;
            l[row]=-OSQP_INFTY;u[row]=faces(f,2);++row;
        }
        double w=std::sqrt(height[n-1]/9.81);
        A(row,n-1)=faces(f,0);A(row,4*n-1)=faces(f,1);
        A(row,2*n-1)=w*faces(f,0);A(row,5*n-1)=w*faces(f,1);
        l[row]=-OSQP_INFTY;u[row]=faces(f,2);++row;
    }
    require(row==nc,"MPC internal dimensions");MpcResult out;out.qp=solver_.solve(P,q,A,l,u,1e-5,.03);
    out.position=ref;out.velocity=Mat::Zero(n,3);out.acceleration=Mat::Zero(n,3);out.zmp=Mat::Zero(n,2);
    if(out.qp.valid){
        for(int axis=0;axis<2;++axis){int b=axis*3*n;for(int k=0;k<n;++k){out.position(k,axis)=out.qp.x[b+k];out.velocity(k,axis)=out.qp.x[b+n+k];
            out.acceleration(k,axis)=out.qp.x[b+2*n+k];out.zmp(k,axis)=out.position(k,axis)-height[k]/9.81*out.acceleration(k,axis);}}
    }
    out.next_position=out.position.row(1);out.next_velocity=out.velocity.row(1);out.next_acceleration=out.acceleration.row(0);return out;
}
WholeBodyController::WholeBodyController(RigidModel& m,const Vec& nominal,double dt,const Mat& limits)
 :model_(m),nominal_(nominal),dt_(dt),actuator_limits_(limits){
    require(nominal.size()==m.nu()&&limits.rows()==m.nu()&&limits.cols()==2&&dt>0,"WBC construction");
}
WbcResult WholeBodyController::solve(const V3& cref,const V3& cv,const V3& ca,const M3& torso,
 const Eigen::Matrix<double,2,3>& feet,const Eigen::Matrix<double,2,3>& fv,const Eigen::Matrix<double,2,3>& fa,
 const std::vector<M3>& rotation,const Eigen::Vector2i& contacts,const Eigen::Matrix<double,2,3>& normals,
 double mu,const Mat& hands,const std::vector<std::string>& hand_bodies,const Mat& pelvis_reference,double joint_reserve,double barrier_gain,bool material_kinematics,
 const V3& momentum_rate,double moment_weight,bool moment_on_degenerate_only,double com_weight,const Mat& force_reference,double force_weight,double knee_reserve,
 const Mat& foot_angular_velocity,const Mat& foot_angular_acceleration,const Vec& posture_reference){
    require(mu>0&&mu<=2&&rotation.size()==2&&hands.rows()==int(hand_bodies.size())&&hands.cols()==3,"WBC contact/task input");
    require(pelvis_reference.size()==0||(pelvis_reference.rows()==3&&pelvis_reference.cols()==3&&pelvis_reference.allFinite()),"WBC pelvis task");
    require(std::isfinite(joint_reserve)&&joint_reserve>=0.&&joint_reserve<=.15
        &&std::isfinite(barrier_gain)&&barrier_gain>=0.&&barrier_gain<=40.,"WBC joint reserve/barrier gain");
    require(momentum_rate.allFinite()&&std::isfinite(moment_weight)&&moment_weight>=0.,"WBC centroidal moment reference/weight");
    require(std::isfinite(com_weight)&&com_weight>0.,"WBC CoM task weight");
    require(std::isfinite(force_weight)&&force_weight>=0.,"WBC contact force weight");
    require(force_reference.size()==0||(force_reference.rows()==2&&force_reference.cols()==3&&force_reference.allFinite()),"WBC two-foot force reference");
    require(force_weight==0.||force_reference.size()!=0,"WBC positive force weight requires reference");
    require(std::isfinite(knee_reserve)&&knee_reserve>=0.&&knee_reserve<=.5,"WBC knee position reserve");
    require(foot_angular_velocity.size()==0||(foot_angular_velocity.rows()==2&&foot_angular_velocity.cols()==3&&foot_angular_velocity.allFinite()),"WBC two-foot angular velocity");
    require(foot_angular_acceleration.size()==0||(foot_angular_acceleration.rows()==2&&foot_angular_acceleration.cols()==3&&foot_angular_acceleration.allFinite()),"WBC two-foot angular acceleration");
    require(posture_reference.size()==0||(posture_reference.size()==model_.nu()&&posture_reference.allFinite()),"WBC posture reference");
    if(posture_reference.size()){
        const Mat limits=model_.limits();
        require((posture_reference.array()>=limits.col(0).array()).all()&&(posture_reference.array()<=limits.col(1).array()).all(),"WBC posture reference outside physical joint range");
    }
    if(force_reference.size())for(int side=0;side<2;++side)
        require(contacts[side]||force_reference.row(side).norm()<1e-8,"WBC force reference on inactive contact");
    // Contact mode changes alter the number of physical force variables;
    // initialize a new working set rather than carrying a stale contact set.
    if(contacts!=previous_contacts_){solver_.reset();previous_contacts_=contacts;}
    auto& m=model_;auto state=m.state();Mat separation=m.self_separation();
    int active=int(contacts[0]!=0)+int(contacts[1]!=0),nf=12*active;
    int nv=m.nv(),nu=m.nu(),nx=nv+nf,contact_rows=6*active;
    std::vector<Mat> point_jacobians(2),contact_basis(2);std::vector<Vec> contact_rhs(2);
    Eigen::Vector2i ranks=Eigen::Vector2i::Zero();
    if(material_kinematics){
        contact_rows=0;Vec velocity=m.generalized_velocity();
        for(int side=0;side<2;++side)if(contacts[side]){
            Mat points=m.sole_force_points(side);Mat& J=point_jacobians[side];J.resize(12,nv);Vec rhs(12);
            for(int corner=0;corner<4;++corner){V3 point=points.row(corner).transpose();
                J.block(3*corner,0,3,nv)=m.jacobian(m.foot(side),point);
                rhs.segment<3>(3*corner)=-20.*J.block(3*corner,0,3,nv)*velocity-m.jacobian_dot(m.foot(side),point)*velocity;
            }
            // Select independent material-point translation rows: a point
            // constrains3 DoF, an edge5, a flat patch6. Never weld a line
            // contact into a six-DoF rigid sole; it must be able to flatten.
            Eigen::ColPivHouseholderQR<Mat> qr(J.transpose());qr.setThreshold(1e-9);
            int rank=qr.rank();require(rank>=3&&rank<=6,"material contact kinematic rank");ranks[side]=rank;
            contact_basis[side].resize(rank,nv);contact_rhs[side].resize(rank);
            for(int i=0;i<rank;++i){int selected=qr.colsPermutation().indices()[i];contact_basis[side].row(i)=J.row(selected);contact_rhs[side][i]=rhs[selected];}
            contact_rows+=rank;
        }
    }else for(int side=0;side<2;++side)if(contacts[side])ranks[side]=6;
    int nc=6+contact_rows+nu+nu+nu+20*active+int(separation.rows())+(barrier_gain>0.?nu:0);
    int force_offset[2]={-1,-1},offset=0;
    for(int side=0;side<2;++side)if(contacts[side]){force_offset[side]=offset;offset+=12;}
    // Strict force regularization removes the nearly free corner-force null
    // space. This improves active-set switches without relaxing constraints.
    Mat P=Mat::Identity(nx,nx)*1e-3,A=Mat::Zero(nc,nx);Vec q=Vec::Zero(nx),lo=Vec::Constant(nc,-OSQP_INFTY),hi=Vec::Constant(nc,OSQP_INFTY);
    Vec velocity=m.generalized_velocity();Mat M=m.mass_matrix();Vec bias=m.bias();Mat Jf(nf,nv),force_positions=Mat::Zero(8,3);
    auto task=[&](const Mat& J,const Vec& rhs,double weight){P.topLeftCorner(nv,nv).noalias()+=weight*weight*(J.transpose()*J);q.head(nv).noalias()-=weight*weight*(J.transpose()*rhs);};
    Mat Jcom=m.com_jacobian();V3 dJv=bias.head<3>()/M(0,0)-V3(0,0,9.81);
    task(Jcom,ca+65*(cref-state.com)+16*(cv-state.velocity)-dJv,com_weight);
    auto orientation_error=[](const M3& current,const M3& target)->V3{
        V3 e=V3::Zero();for(int i=0;i<3;++i)e+=current.col(i).cross(target.col(i));
        return V3(.5*e); // Materialize: never return an Eigen view of a local variable.
    };
    Mat Jr=m.jacobian(m.torso(),m.body_position(m.torso()),true);
    task(Jr,100*orientation_error(state.torso,torso)-20*Jr*velocity-m.jacobian_dot(m.torso(),m.body_position(m.torso()),true)*velocity,12.);
    int pelvis=m.body_id("pelvis");Mat Jpelvis=m.jacobian(pelvis,m.body_position(pelvis),true);
    M3 pelvis_target=pelvis_reference.size()?M3(pelvis_reference):torso;
    task(Jpelvis,80*orientation_error(m.rotation(pelvis),pelvis_target)-18*Jpelvis*velocity
        -m.jacobian_dot(pelvis,m.body_position(pelvis),true)*velocity,12.);
    Mat joint=Mat::Zero(nu,nv);for(int i=0;i<nu;++i)joint(i,m.velocity_indices()[i])=1;
    const Vec& desired_nominal=posture_reference.size()?posture_reference:nominal_;
    Mat posture=joint;Vec posture_acc=20*(desired_nominal-m.joint_positions())-9*m.joint_velocities();
    for(int i=12;i<nu;++i){posture.row(i)*=3.;posture_acc[i]*=3.;}
    task(posture,posture_acc,.35);
    int row=6;
    for(int side=0;side<2;++side){
        int body=m.foot(side);V3 point=state.feet.row(side);Mat J=m.jacobian(body,point),R=m.jacobian(body,point,true);
        V3 linear=fa.row(side).transpose()+150*(feet.row(side).transpose()-point)+25*(fv.row(side).transpose()-J*velocity)-m.jacobian_dot(body,point)*velocity;
        V3 angular=100*orientation_error(state.foot_rotation[side],rotation[side])-20*R*velocity-m.jacobian_dot(body,point,true)*velocity;
        // Match the source staircase's angular task feedforward in world axes.
        // These references remain inside the same dynamics/contact/limit QP.
        if(foot_angular_velocity.size())angular+=20*foot_angular_velocity.row(side).transpose();
        if(foot_angular_acceleration.size())angular+=foot_angular_acceleration.row(side).transpose();
        if(contacts[side]&&material_kinematics&&ranks[side]<6){int rank=ranks[side];
            A.block(row,0,rank,nv)=contact_basis[side];lo.segment(row,rank)=hi.segment(row,rank)=contact_rhs[side];row+=rank;
            task(J,linear,25.);task(R,angular,12.);
        }else if(contacts[side]){
            // A nondegenerate flat patch already constrains the whole sole.
            // Retain its validated pose stabilization; only edge/point modes
            // need the material pivot instead of a rigid-foot correction.
            A.block(row,0,3,nv)=J;lo.segment<3>(row)=hi.segment<3>(row)=linear;
            A.block(row+3,0,3,nv)=R;lo.segment<3>(row+3)=hi.segment<3>(row+3)=angular;row+=6;}
        else{task(J,linear,25.);task(R,angular,1.5);}
        if(contacts[side]){
            Mat points=m.sole_force_points(side);force_positions.block<4,3>(4*side,0)=points;
            for(int corner=0;corner<4;++corner)
                Jf.block(force_offset[side]+3*corner,0,3,nv)=m.jacobian(body,points.row(corner).transpose());
        }
    }
    if(force_weight>0.)for(int side=0;side<2;++side)if(contacts[side]){
        // Track the MPC foot's resultant through the SAME four material forces
        // used by floating dynamics. No force variable exists for an air foot.
        Mat sum=Mat::Zero(3,nx);
        for(int corner=0;corner<4;++corner)sum.block<3,3>(0,nv+force_offset[side]+3*corner)=M3::Identity();
        P.noalias()+=force_weight*sum.transpose()*sum;
        q.noalias()-=force_weight*sum.transpose()*force_reference.row(side).transpose();
    }
    // A full flat sole constrains all6 DoF and has validated posture feedback.
    // A point/edge frees a pivot and can require centroidal braking that an
    // upright posture target opposes. The opt-in gate uses CURRENT CAD rank,
    // never a planned future contact, time table, or physics evaluator state.
    bool degenerate=false;
    for(int side=0;side<2;++side)if(contacts[side]&&ranks[side]<6)degenerate=true;
    double applied_weight=moment_on_degenerate_only&&!degenerate?0.:moment_weight;
    if(applied_weight>0.){
        // Carry the MPC's angular-momentum dynamics into the same physical
        // contact-force variables used by floating-base inverse dynamics.
        // Units are angular momentum rate per unit mass (m^2/s^2).
        Mat moment=Mat::Zero(3,nx);
        for(int side=0;side<2;++side)if(contacts[side])for(int corner=0;corner<4;++corner){
            V3 r=force_positions.row(4*side+corner).transpose()-state.com;M3 cross;
            cross<<0.,-r.z(),r.y(),r.z(),0.,-r.x(),-r.y(),r.x(),0.;
            moment.block<3,3>(0,nv+force_offset[side]+3*corner)=cross/state.mass;
        }
        P.noalias()+=applied_weight*moment.transpose()*moment;
        q.noalias()-=applied_weight*moment.transpose()*momentum_rate;
    }
    for(int i=0;i<hands.rows();++i){int body=m.body_id(hand_bodies[i]);V3 p=m.body_position(body);Mat J=m.jacobian(body,p);
        task(J,100*(hands.row(i).transpose()-p)-20*J*velocity-m.jacobian_dot(body,p)*velocity,2.);}
    A.block(0,0,6,nv)=M.topRows(6);A.block(0,nv,6,nf)=-Jf.leftCols(6).transpose();lo.head(6)=hi.head(6)=-bias.head(6);
    Mat motor(nu,nx);for(int i=0;i<nu;++i){int j=m.velocity_indices()[i];motor.row(i).head(nv)=M.row(j);motor.row(i).tail(nf)=-Jf.col(j).transpose();}
    A.block(row,0,nu,nx)=motor;for(int i=0;i<nu;++i){lo[row+i]=actuator_limits_(i,0)-bias[m.velocity_indices()[i]];hi[row+i]=actuator_limits_(i,1)-bias[m.velocity_indices()[i]];}row+=nu;
    const Mat physical_ranges=m.limits();Mat ranges=physical_ranges;Vec qp=m.joint_positions(),qv=m.joint_velocities();double horizon=.12;
    ranges.col(0).array()+=joint_reserve;ranges.col(1).array()-=joint_reserve;
    // Keep cautious postures on the forward-bending branch before release;
    // applying this only after lift can require initially dipping the foot
    // to cross a straight-knee singularity. Physical ranges are unchanged.
    if(knee_reserve>0.)for(int i=0;i<nu;++i){
        if(m.names[i].find("knee_joint")!=std::string::npos)
            ranges(i,0)=std::max(ranges(i,0),physical_ranges(i,0)+knee_reserve);
    }
    require((ranges.col(0).array()<ranges.col(1).array()).all(),"WBC joint reserve exceeds range");
    A.block(row,0,nu,nv)=joint;lo.segment(row,nu)=2*(ranges.col(0)-qp-horizon*qv)/(horizon*horizon);
    hi.segment(row,nu)=2*(ranges.col(1)-qp-horizon*qv)/(horizon*horizon);row+=nu;
    A.block(row,0,nu,nv)=joint;lo.segment(row,nu)=(-Vec::Constant(nu,20)-qv)/horizon;hi.segment(row,nu)=(Vec::Constant(nu,20)-qv)/horizon;row+=nu;
    if(barrier_gain>0.){
        // A single future endpoint permits crossing a stop and returning
        // before that endpoint. Constrain the continuous model's relative
        // degree-two position barriers to start braking before the stop.
        A.block(row,0,nu,nv)=joint;
        lo.segment(row,nu)=-2.*barrier_gain*qv-barrier_gain*barrier_gain*(qp-ranges.col(0));
        hi.segment(row,nu)=-2.*barrier_gain*qv+barrier_gain*barrier_gain*(ranges.col(1)-qp);row+=nu;
    }
    for(int side=0;side<2;++side)if(contacts[side]){
        V3 normal=normals.row(side).transpose();require(normal.allFinite()&&normal.norm()>.5,"contact normal");normal.normalize();
        V3 tangent=normal.unitOrthogonal(),other=normal.cross(tangent);
        for(int corner=0;corner<4;++corner){int col=nv+force_offset[side]+3*corner;
            A.block<1,3>(row,col)=normal.transpose();lo[row]=0;hi[row]=600;++row;
            const std::array<V3,4> tangents={tangent,V3(-tangent),other,V3(-other)};
            for(const V3& axis:tangents){A.block<1,3>(row,col)=(axis-mu/std::sqrt(2.)*normal).transpose();hi[row]=0;++row;}
        }
    }
    if(separation.rows()){
        A.block(row,0,separation.rows(),nv)=separation.leftCols(nv);
        lo.segment(row,separation.rows())=separation.col(nv);row+=separation.rows();
    }
    require(row==nc,"WBC internal rows");WbcResult out;out.qp=solver_.solve(P,q,A,lo,hi,1e-4,.02);
    out.torque=Vec::Zero(nu);out.acceleration=Vec::Zero(nv);out.forces.setZero();out.force_positions=force_positions;out.contact_kinematic_rank=ranks;
    out.centroidal_moment_weight_applied=applied_weight;
    if(out.qp.valid){out.acceleration=out.qp.x.head(nv);
        for(int i=0;i<nu;++i)out.torque[i]=motor.row(i).dot(out.qp.x)+bias[m.velocity_indices()[i]];
        for(int side=0;side<2;++side)if(contacts[side])for(int corner=0;corner<4;++corner)
            out.forces.row(4*side+corner)=out.qp.x.segment<3>(nv+force_offset[side]+3*corner);
        out.dynamics_residual=(A.topRows(6)*out.qp.x-lo.head(6)).lpNorm<Eigen::Infinity>();}
    return out;
}
}
