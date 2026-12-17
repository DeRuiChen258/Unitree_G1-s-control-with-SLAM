#include "visual/free_space.hpp"
#include <Eigen/LU>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
namespace visual {
void DepthFreeSpace::observe(int camera_id,Eigen::Matrix<float,Eigen::Dynamic,Eigen::Dynamic,Eigen::RowMajor> depth,
 const Eigen::Matrix3d& K,const Eigen::Matrix4d& T,double timestamp,std::uint64_t sequence,double maximum_depth,double zero_miss_ray_range){
    if(camera_id<0||camera_id>=3||depth.rows()<2||depth.cols()<2||depth.rows()>2048||depth.cols()>2048
       ||!K.allFinite()||K(0,0)<=0||K(1,1)<=0||(K.row(2)-Eigen::RowVector3d(0,0,1)).norm()>1e-9
       ||!T.allFinite()||(T.row(3)-Eigen::RowVector4d(0,0,0,1)).norm()>1e-9
       ||!std::isfinite(timestamp)||timestamp<0||!std::isfinite(maximum_depth)||maximum_depth<=.08||maximum_depth>50.
       ||!std::isfinite(zero_miss_ray_range)||zero_miss_ray_range<0||zero_miss_ray_range>50.
       ||(zero_miss_ray_range>0&&zero_miss_ray_range<=.08))
        throw std::invalid_argument("depth free-space observation schema");
    if(!std::isfinite(K.determinant())||std::abs(K.determinant())<1e-12)throw std::invalid_argument("singular depth free-space intrinsics");
    Eigen::Matrix3d R=T.topLeftCorner<3,3>();
    if((R.transpose()*R-Eigen::Matrix3d::Identity()).norm()>1e-6||std::abs(R.determinant()-1.)>1e-6)
        throw std::invalid_argument("depth free-space rigid transform");
    auto frame=std::make_shared<Frame>();frame->depth=std::move(depth);frame->K=K;frame->Kinv=K.inverse();
    frame->R=R;frame->origin=T.topRightCorner<3,1>();frame->timestamp=timestamp;frame->sequence=sequence;frame->maximum_depth=maximum_depth;
    frame->zero_miss_ray_range=zero_miss_ray_range;
    std::lock_guard<std::mutex> lock(mutex_);auto& history=frames_[camera_id];
    if(!history.empty()&&(timestamp<=history.back()->timestamp||sequence<=history.back()->sequence))throw std::invalid_argument("replayed depth free-space frame");
    history.push_back(std::move(frame));
    while(history.size()>32||timestamp-history.front()->timestamp>2.)history.pop_front();
}
FreeSpaceCheck DepthFreeSpace::box(const Eigen::Vector3d& lower,const Eigen::Vector3d& upper,double now,double maximum_age,double clearance)const{
    if(!lower.allFinite()||!upper.allFinite()||(lower.array()>=upper.array()).any()||(upper-lower).maxCoeff()>3.
       ||!std::isfinite(now)||now<0||!std::isfinite(maximum_age)||maximum_age<=0||maximum_age>2.
       ||!std::isfinite(clearance)||clearance<0||clearance>.1)throw std::invalid_argument("depth free-space box schema");
    std::array<std::deque<std::shared_ptr<const Frame>>,3> frames;
    {std::lock_guard<std::mutex> lock(mutex_);frames=frames_;}
    FreeSpaceCheck out;int rays=0;
    for(int camera=0;camera<3;++camera){
        for(auto it=frames[camera].rbegin();it!=frames[camera].rend();++it){
            const auto& f=*it;if(now<f->timestamp)continue;if(now-f->timestamp>maximum_age)break;
            auto result=evaluate(*f,camera,lower,upper,clearance);rays+=result.rays;
            if(!result.free&&!result.occupied)continue;
            // The newest direct observation wins. A newer obstacle cannot
            // be cleared by an old free view; a later full free observation
            // can confirm that a previously observed object has moved away.
            if(result.source_timestamp>out.source_timestamp+1e-9
               ||(std::abs(result.source_timestamp-out.source_timestamp)<=1e-9&&result.occupied))out=result;
            break;
        }
    }
    out.rays=rays;return out;
}
FreeSpaceCheck DepthFreeSpace::evaluate(const Frame& frame,int camera,const Eigen::Vector3d& lower,const Eigen::Vector3d& upper,double clearance){
        const Frame* f=&frame;FreeSpaceCheck out;
        double u0=INFINITY,v0=INFINITY,u1=-INFINITY,v1=-INFINITY;bool front=true;
        for(int corner=0;corner<8;++corner){
            Eigen::Vector3d p;for(int axis=0;axis<3;++axis)p[axis]=(corner&(1<<axis))?upper[axis]:lower[axis];
            Eigen::Vector3d c=f->R.transpose()*(p-f->origin);
            if(!c.allFinite()||c.z()<=.08){front=false;break;}
            Eigen::Vector3d uv=f->K*c;double u=uv.x()/uv.z(),v=uv.y()/uv.z();
            if(!std::isfinite(u)||!std::isfinite(v)){front=false;break;}
            u0=std::min(u0,u);u1=std::max(u1,u);v0=std::min(v0,v);v1=std::max(v1,v);
        }
        if(!front)return out;
        bool fully_visible=u0>=0&&v0>=0&&u1<=f->depth.cols()-1&&v1<=f->depth.rows()-1;
        if(u1<0||v1<0||u0>f->depth.cols()-1||v0>f->depth.rows()-1)return out;
        int x0=int(std::floor(std::clamp(u0,0.,double(f->depth.cols()-1))));
        int x1=int(std::ceil(std::clamp(u1,0.,double(f->depth.cols()-1))));
        int y0=int(std::floor(std::clamp(v0,0.,double(f->depth.rows()-1))));
        int y1=int(std::ceil(std::clamp(v1,0.,double(f->depth.rows()-1))));
        bool clear=fully_visible;int rays=0;
        for(int y=y0;y<=y1;++y)for(int x=x0;x<=x1;++x){
            // Optical depth is the ray parameter because K^-1*[u,v,1]
            // has z=1. Slabs use the actual world AABB, not its screen box.
            Eigen::Vector3d ray=f->R*(f->Kinv*Eigen::Vector3d(x,y,1.));double enter=0.,leave=INFINITY;bool intersects=true;
            for(int axis=0;axis<3;++axis){
                if(std::abs(ray[axis])<1e-12){if(f->origin[axis]<lower[axis]||f->origin[axis]>upper[axis]){intersects=false;break;}}
                else{double a=(lower[axis]-f->origin[axis])/ray[axis],b=(upper[axis]-f->origin[axis])/ray[axis];
                    if(a>b)std::swap(a,b);
                    enter=std::max(enter,a);leave=std::min(leave,b);
                    if(enter>leave){intersects=false;break;}}
            }
            if(!intersects||leave<=0)continue;
            ++rays;++out.rays;double depth=f->depth(y,x);
            // Opt-in ideal pinhole renderer contract only. Its zero sentinel
            // certifies a miss within a RADIAL far range, not an optical z.
            // NaN/dropout and generic camera zeros remain unknown. Never turn
            // the far clip into a fictitious observed surface.
            if(depth==0.&&f->zero_miss_ray_range>0){
                if(leave+clearance>=f->zero_miss_ray_range/ray.norm())clear=false;
                continue;
            }
            if(!std::isfinite(depth)||depth<=.08||depth>f->maximum_depth){clear=false;continue;}
            if(depth>=enter-clearance&&depth<=leave+clearance){
                out.free=false;out.occupied=true;out.camera_id=camera;out.source_timestamp=f->timestamp;
                out.reason="observed_surface_intersects_box";return out;
            }
            if(depth<leave+clearance)clear=false;
        }
        if(clear&&rays){out.free=true;out.camera_id=camera;out.source_timestamp=f->timestamp;out.reason="observed_depth_rays_clear_box";}
        else out.reason="unobserved_occluded_or_stale_box";
        return out;
}
}
