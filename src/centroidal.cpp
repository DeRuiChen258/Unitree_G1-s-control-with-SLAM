#include "visual/control.hpp"
#include <cmath>
#include <array>
#include <algorithm>
#include <stdexcept>
namespace visual {
V3 RigidModel::angular_momentum()const{
    Eigen::Matrix<double,3,Eigen::Dynamic,Eigen::RowMajor> H(3,nv());
    mj_angmomMat(model_,data_,H.data(),pelvis_);return H*generalized_velocity();
}
CentroidalMpc::CentroidalMpc(int n,double dt):horizon_(n),dt_(dt){
    if(n<4||n>40||dt<=0||dt>.1)throw std::invalid_argument("centroidal MPC horizon");
}
CentroidalResult CentroidalMpc::solve(const V3& pos,const V3& vel,const V3& angular,double mass,const V3& target,double ground,
                                   const Mat& feet,const Eigen::MatrixXi& contact,const Mat& ground_plan,const std::vector<Mat>& vertices,const Mat& state_reference,const Mat& minimum_force){
    // Condense the same exact linear state dynamics into contact variables.
    // Default mode retains the original point-contact problem unchanged.
    int n=horizon_;bool material=!vertices.empty();
    if(material){
        if(vertices.size()!=2&&vertices.size()!=std::size_t(2*n))throw std::invalid_argument("MPC two static or two-per-stage material support sets");
        for(const Mat& points:vertices)
            if(points.rows()!=4||points.cols()!=3||!points.allFinite()||points.rowwise().norm().maxCoeff()>.3)
                throw std::invalid_argument("MPC four relative CAD material points per sole");
    }
    auto support=[&](int k,int side)->const Mat&{return vertices[vertices.size()==2?side:2*k+side];};
    if(!pos.allFinite()||!vel.allFinite()||!angular.allFinite()||!target.allFinite()||mass<=0||!std::isfinite(mass)||!std::isfinite(ground)
       ||feet.rows()!=n||feet.cols()!=6||!feet.allFinite()||contact.rows()!=n||contact.cols()!=2||((contact.array()!=0)&&(contact.array()!=1)).any())
        throw std::invalid_argument("centroidal MPC state/contact schema");
    if(state_reference.size()&&(state_reference.rows()!=n||state_reference.cols()!=6||!state_reference.allFinite()
       ||(state_reference.leftCols(3).rowwise()-pos.transpose()).cwiseAbs().maxCoeff()>2.
       ||state_reference.rightCols(3).cwiseAbs().maxCoeff()>2.))throw std::invalid_argument("MPC position/velocity reference horizon");
    if(ground_plan.size()&&(ground_plan.rows()!=n||(ground_plan.cols()!=1&&ground_plan.cols()!=2)||!ground_plan.allFinite()
       ||(ground_plan.col(0).array()>ground_plan.col(ground_plan.cols()-1).array()).any()))throw std::invalid_argument("centroidal MPC ground plan schema");
    if(minimum_force.size()&&(minimum_force.rows()!=n||minimum_force.cols()!=2||!minimum_force.allFinite()
       ||(minimum_force.array()<0.).any()||(minimum_force.array()>600.).any()
       ||((minimum_force.array()>0.)&&(contact.array()==0)).any()))throw std::invalid_argument("MPC minimum force requires an actual scheduled contact");
    auto ground_lower=[&](int k){return ground_plan.size()?ground_plan(k,0):ground;};
    auto ground_upper=[&](int k){return ground_plan.size()?ground_plan(k,ground_plan.cols()-1):ground;};
    Mat capture_faces(0,3);double capture_time=0.,capture_reserve=0.;
    if(material){
        int active=contact.row(n-1).sum();
        if(active){Mat projection(4*active,3);int point=0;double level=0.;
            for(int side=0;side<2;++side)if(contact(n-1,side)){
                level+=feet(n-1,3*side+2);
                for(int corner=0;corner<4;++corner){projection.row(point)=feet.block<1,3>(n-1,3*side)+support(n-1,side).row(corner);projection(point++,2)=0.;}
            }
            capture_faces=support_polygon_from_points(projection);
            double height=(state_reference.size()?state_reference(n-1,2):pos.z())-level/active;
            capture_time=std::sqrt(std::clamp(height,.3,.9)/9.81);
            Eigen::Vector2d centre=projection.leftCols(2).colwise().mean().transpose();
            double margin=(capture_faces.col(2)-capture_faces.leftCols(2)*centre).minCoeff();
            capture_reserve=std::min(.003,std::max(0.,.1*margin));
        }
    }
    int nx=(material?12:6)*n,nc=(material?48:16)*n+capture_faces.rows();
    Mat P=Mat::Identity(nx,nx)*1e-5,A=Mat::Zero(nc,nx);Vec q=Vec::Zero(nx),lo=Vec::Constant(nc,-1e20),hi=Vec::Constant(nc,1e20);
    auto f=[&](int k,int side){return material?12*k+6*side:6*k+3*side;};
    auto skew=[](const V3& r){M3 cross;cross<<0,-r.z(),r.y(),r.z(),0,-r.x(),-r.y(),r.x(),0;return cross;};
    int row=0;const double g=9.81,dt=dt_;
    std::vector<Mat> C(n,Mat::Zero(3,nx)),V=C,H=C;
    std::vector<V3> cb(n),vb(n),hb(n);cb[0]=pos;vb[0]=vel;hb[0]=angular;
    for(int k=0;k<n;++k){
        V3 nominal;
        if(state_reference.size())nominal=state_reference.row(k).head<3>().transpose();
        else{nominal=pos+target*(k*dt);nominal.z()=pos.z()+.5*(ground_lower(k)+ground_upper(k)-ground_lower(0)-ground_upper(0));}
        // Tracking error cannot instantaneously move the physical moment arm.
        // Anchor the dynamics linearization at the measured initial CoM;
        // retain the requested relative motion for later linearization points.
        V3 linearization=nominal;
        if(state_reference.size())linearization=pos+nominal-state_reference.row(0).head<3>().transpose();
        for(int axis=0;axis<3;++axis){
            double pw=axis==2?5.:10.,vw=axis==2?20.:80.;
            P.noalias()+=pw*C[k].row(axis).transpose()*C[k].row(axis);
            q.noalias()+=pw*(cb[k][axis]-nominal[axis])*C[k].row(axis).transpose();
            if(state_reference.size()){
                // Track reference error dynamics v-v_ref+K*(p-p_ref).
                // This closes stationary position error inside the constrained
                // MPC, without a parallel gait PD task in the WBC.
                constexpr double gain=1.5;
                Vec map=V[k].row(axis).transpose()+gain*C[k].row(axis).transpose();
                double error=vb[k][axis]-state_reference(k,3+axis)+gain*(cb[k][axis]-nominal[axis]);
                P.noalias()+=vw*map*map.transpose();q.noalias()+=vw*error*map;
            }else{
                P.noalias()+=vw*V[k].row(axis).transpose()*V[k].row(axis);
                q.noalias()+=vw*(vb[k][axis]-target[axis])*V[k].row(axis).transpose();
            }
            P.noalias()+=8.*H[k].row(axis).transpose()*H[k].row(axis);
            q.noalias()+=8.*hb[k][axis]*H[k].row(axis).transpose();
            if(!material)for(int side=0;side<2;++side)P(f(k,side)+axis,f(k,side)+axis)+=.03;
        }
        if(material)for(int side=0;side<2;++side){int base=f(k,side);
            P(base,base)+=.03;P(base+1,base+1)+=.03;
            P.block<4,4>(base+2,base+2).array()+=.03;
            P.block<4,4>(base+2,base+2).diagonal().array()+=1e-4;
        }
        if(k<n-1){
            C[k+1]=C[k]+dt*V[k];V[k+1]=V[k];H[k+1]=H[k];
            cb[k+1]=cb[k]+dt*vb[k]+V3(0,0,-.5*dt*dt*g);
            vb[k+1]=vb[k]+V3(0,0,-dt*g);hb[k+1]=hb[k];
            for(int side=0;side<2;++side){int base=f(k,side);V3 origin=feet.block<1,3>(k,3*side).transpose();
                if(!material){
                    M3 cross=skew(origin-linearization);
                    C[k+1].block<3,3>(0,base)+=.5*dt*dt*g*M3::Identity();
                    V[k+1].block<3,3>(0,base)+=dt*g*M3::Identity();
                    H[k+1].block<3,3>(0,base)+=dt*g*cross;
                }else{
                    // Each corner has normal pressure, while tangential force
                    // is shared equally. This is a realizable inner cone of
                    // the per-corner friction pyramids used by the WBC.
                    V3 centre=origin+support(k,side).colwise().mean().transpose();
                    C[k+1].block<2,2>(0,base)+=.5*dt*dt*g*M3::Identity().topLeftCorner<2,2>();
                    V[k+1].block<2,2>(0,base)+=dt*g*M3::Identity().topLeftCorner<2,2>();
                    H[k+1].block<3,2>(0,base)+=dt*g*skew(centre-linearization).leftCols<2>();
                    for(int corner=0;corner<4;++corner){int col=base+2+corner;
                        C[k+1](2,col)+=.5*dt*dt*g;V[k+1](2,col)+=dt*g;
                        H[k+1].col(col)+=dt*g*skew(origin+support(k,side).row(corner).transpose()-linearization).col(2);
                    }
                }
            }
        }
    }
    for(int face=0;face<capture_faces.rows();++face){
        A.row(row)=capture_faces(face,0)*(C[n-1].row(0)+capture_time*V[n-1].row(0))
                  +capture_faces(face,1)*(C[n-1].row(1)+capture_time*V[n-1].row(1));
        hi[row]=capture_faces(face,2)-capture_reserve-capture_faces.row(face).head<2>().dot(cb[n-1].head<2>()+capture_time*vb[n-1].head<2>());++row;
    }
    for(int k=0;k<n;++k){
        for(int side=0;side<2;++side){int base=f(k,side);
            if(!material){
                A(row,base+2)=1.;lo[row]=minimum_force.size()?minimum_force(k,side)/(mass*g):0.;hi[row]=contact(k,side)?600./(mass*g):0.;++row;
                for(int axis=0;axis<2;++axis)for(double sign:{-1.,1.}){A(row,base+axis)=sign;A(row,base+2)=-.5/std::sqrt(2.);hi[row]=0.;++row;}
            }else{
                for(int corner=0;corner<4;++corner){A(row,base+2+corner)=1.;lo[row]=0.;hi[row]=contact(k,side)?600./(mass*g):0.;++row;}
                A.block<1,4>(row,base+2).setOnes();lo[row]=minimum_force.size()?minimum_force(k,side)/(mass*g):0.;hi[row]=contact(k,side)?600./(mass*g):0.;++row;
                for(int corner=0;corner<4;++corner)for(int axis=0;axis<2;++axis)for(double sign:{-1.,1.}){
                    A(row,base+axis)=sign/4.;A(row,base+2+corner)=-.5/std::sqrt(2.);hi[row]=0.;++row;
                }
            }
        }
        A.row(row)=C[k].row(2);lo[row]=ground_lower(k)+.48-cb[k].z();hi[row]=ground_upper(k)+.82-cb[k].z();++row;
        for(int axis=0;axis<3;++axis){A.row(row)=V[k].row(axis);lo[row]=-2.-vb[k][axis];hi[row]=2.-vb[k][axis];++row;}
        for(int axis=0;axis<2;++axis){A.row(row)=H[k].row(axis);lo[row]=-.5-hb[k][axis];hi[row]=.5-hb[k][axis];++row;}
    }
    if(row!=nc)throw std::logic_error("centroidal MPC dimensions");
    CentroidalResult out;out.qp=solver_.solve(P,q,A,lo,hi,1e-5,.03);out.next_acceleration.setZero();
    out.raw_solver_forces=Mat::Zero(n,6);out.realized_contact_variables=out.qp.x;
    out.realized_constraint_violation=out.qp.violation;
    if(out.qp.valid){bool projected=false;
        for(int k=0;k<n;++k)for(int side=0;side<2;++side){int base=f(k,side);
            V3 raw=mass*g*V3(out.qp.x[base],out.qp.x[base+1],material?out.qp.x.segment(base+2,4).sum():out.qp.x[base+2]);
            out.raw_solver_forces.block<1,3>(k,3*side)=raw.transpose();
            if(minimum_force.size()&&!contact(k,side)){
                // A scheduled air foot has EXACTLY zero physical force. Keep
                // the raw solver result for audit, but do not send numerical
                // equality residuals through the strict WBC contact schema.
                double variable_residual=mass*g*out.qp.x.segment(base,material?6:3).cwiseAbs().maxCoeff();
                out.inactive_force_roundoff_N=std::max(out.inactive_force_roundoff_N,std::max(raw.cwiseAbs().maxCoeff(),variable_residual));
                out.realized_contact_variables.segment(base,material?6:3).setZero();projected=true;
            }
        }
        if(projected){
            Vec residual=A*out.realized_contact_variables;
            out.realized_constraint_violation=std::max(0.,std::max((lo-residual).maxCoeff(),(residual-hi).maxCoeff()));
            // Same primal tolerance as the original native solve. Projection
            // may NEVER hide a violation of the coupled state/capture bounds.
            if(out.realized_constraint_violation>1e-4){
                out.qp.valid=false;out.qp.status="Inactive-force projection violates MPC constraints";solver_.reset();
            }
        }
    }
    out.position=out.velocity=out.momentum=Mat::Zero(n,3);out.forces=out.contact_moments=Mat::Zero(n,6);
    out.contact_point_forces=Mat::Zero(material?n:0,24);
    if(out.qp.valid){for(int k=0;k<n;++k){
            const Vec& x=out.realized_contact_variables;
            out.position.row(k)=C[k]*x+cb[k];out.velocity.row(k)=V[k]*x+vb[k];out.momentum.row(k)=H[k]*x+hb[k];
            if(!material)out.forces.row(k)=mass*g*x.segment<6>(f(k,0));
            else for(int side=0;side<2;++side){int base=f(k,side);V3 force=V3::Zero(),moment=V3::Zero();
                for(int corner=0;corner<4;++corner){V3 point_force=mass*g*V3(x[base]/4.,x[base+1]/4.,x[base+2+corner]);
                    force+=point_force;moment+=V3(support(k,side).row(corner).transpose()).cross(point_force);
                    out.contact_point_forces.block<1,3>(k,12*side+3*corner)=point_force.transpose();
                }
                out.forces.block<1,3>(k,3*side)=force.transpose();out.contact_moments.block<1,3>(k,3*side)=moment.transpose();
            }
        }
        out.next_acceleration=(out.forces.block<1,3>(0,0).transpose()+out.forces.block<1,3>(0,3).transpose())/mass-V3(0,0,g);
    }
    return out;
}
}
