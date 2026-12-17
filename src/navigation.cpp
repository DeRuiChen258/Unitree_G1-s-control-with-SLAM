#include "visual/navigation.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <stdexcept>
namespace visual {
NavigationMap::NavigationMap(double x,double y,double r,int w,int h):x0_(x),y0_(y),resolution_(r),width_(w),height_(h){
    if(!std::isfinite(x)||!std::isfinite(y)||r<=0||w<3||h<3||int64_t(w)*h>1000000)throw std::invalid_argument("navigation grid");
    cells_.resize(std::size_t(w)*h);
}
int NavigationMap::index(double x,double y)const{
    double xx=(x-x0_)/resolution_,yy=(y-y0_)/resolution_;
    if(!std::isfinite(xx)||!std::isfinite(yy)||xx<0||yy<0||xx>=width_||yy>=height_)return -1;
    return int(yy)*width_+int(xx);
}
void NavigationMap::update(const Eigen::Matrix<float,Eigen::Dynamic,3,Eigen::RowMajor>& points,double ts){
    if(!std::isfinite(ts)||ts<0)throw std::invalid_argument("map timestamp");
    struct Sum{float lo=INFINITY,hi=-INFINITY;int n=0;};
    std::vector<Sum> frame(cells_.size());
    for(int n=0;n<points.rows();++n){
        if(!points.row(n).allFinite())continue;
        int i=index(points(n,0),points(n,1));if(i<0)continue;
        auto& s=frame[i];s.lo=std::min(s.lo,points(n,2));s.hi=std::max(s.hi,points(n,2));++s.n;
    }
    for(std::size_t i=0;i<frame.size();++i)if(frame[i].n>=2){
        const auto& s=frame[i];auto& c=cells_[i];if(ts<c.timestamp)continue;
        c.height=s.lo;c.maximum=s.hi;c.roughness=s.hi-s.lo;c.count=s.n;c.timestamp=ts;c.contact_prior=false;
    }
}
void NavigationMap::contact_support(const Eigen::Matrix<double,2,3>& feet,const Eigen::Vector2i& contact,double ts){
    if(!feet.allFinite()||!std::isfinite(ts))throw std::invalid_argument("contact support input");
    // Only the current stance support hull is a navigation start prior.
    // It is not visual evidence and is NEVER accepted as a future foothold patch.
    for(int side=0;side<2;++side)if(contact[side]){
        int center=index(feet(side,0),feet(side,1));if(center<0)continue;
        int r=std::ceil(.09/resolution_);
        for(int dy=-r;dy<=r;++dy)for(int dx=-r;dx<=r;++dx){
            int x=center%width_+dx,y=center/width_+dy;if(x<0||x>=width_||y<0||y>=height_)continue;
            auto& c=cells_[y*width_+x];c.contact_timestamp=ts;
            // A measured stance is a navigation-start prior, never a reason
            // to erase an actual visual measurement or refresh its age.
            if(c.count>=2&&!c.contact_prior)continue;
            c.height=feet(side,2);c.maximum=c.height;c.roughness=0;c.timestamp=ts;c.contact_prior=true;
        }
    }
}
TerrainSample NavigationMap::surface(double x,double y,double now)const{
    TerrainSample out;int i=index(x,y);if(i<0)return out;const auto& c=cells_[i];
    out.age=now-c.timestamp;
    if(c.count<2||c.contact_prior||out.age<0||out.age>4.)return out;
    out.valid=true;out.height=c.height;out.roughness=c.roughness;
    int xx=i%width_,yy=i/width_;
    if(xx>0&&xx<width_-1&&yy>0&&yy<height_-1){
        const auto &l=cells_[i-1],&r=cells_[i+1],&b=cells_[i-width_],&t=cells_[i+width_];
        if(l.count>=2&&r.count>=2&&b.count>=2&&t.count>=2){
            out.normal={-(r.height-l.height)/(2*resolution_),-(t.height-b.height)/(2*resolution_),1};
            out.normal.normalize();
        }
    }return out;
}
bool NavigationMap::traversable(int i,double now,double radius,double ref)const{
    if(i<0||i>=int(cells_.size()))return false;const auto& c=cells_[i];
    bool measured_stance=now>=c.contact_timestamp&&now-c.contact_timestamp<.1;
    if(!measured_stance&&((c.count<2&&!c.contact_prior)||now<c.timestamp||now-c.timestamp>4||c.roughness>.28))return false;
    int n=std::ceil(radius/resolution_),x=i%width_,y=i/width_;
    for(int dy=-n;dy<=n;++dy)for(int dx=-n;dx<=n;++dx){
        if(dx*dx+dy*dy>n*n)continue;
        int xx=x+dx,yy=y+dy;if(xx<0||yy<0||xx>=width_||yy>=height_)return false;
        const auto& q=cells_[yy*width_+xx];
        if(q.count>=2&&now-q.timestamp<=4&&(q.roughness>.28||q.height>ref+.28))return false;
    }return true;
}
CorridorCheck NavigationMap::flat_corridor(const Eigen::Vector3d& origin,const Eigen::Vector2d& heading,double now,double ground,
 double width,double near,double far,double age)const{
    if(!origin.allFinite()||!heading.allFinite()||heading.norm()<.5||!std::isfinite(now)||now<0||!std::isfinite(ground)
       ||!std::isfinite(width)||width<=0||width>1.5||!std::isfinite(near)||near<0||!std::isfinite(far)||far<=near||far>5
       ||!std::isfinite(age)||age<=0||age>4.)throw std::invalid_argument("flat whole-body corridor schema");
    Eigen::Vector2d f=heading.normalized(),l(-f.y(),f.x());double reserve=resolution_*std::sqrt(.5);
    Eigen::Vector2d lower=Eigen::Vector2d::Constant(INFINITY),upper=Eigen::Vector2d::Constant(-INFINITY);
    for(double d:{near-reserve,far+reserve})for(double w:{-width-reserve,width+reserve}){
        Eigen::Vector2d p=origin.head<2>()+d*f+w*l;lower=lower.cwiseMin(p);upper=upper.cwiseMax(p);}
    int x0=int(std::floor((lower.x()-x0_)/resolution_)),x1=int(std::floor((upper.x()-x0_)/resolution_));
    int y0=int(std::floor((lower.y()-y0_)/resolution_)),y1=int(std::floor((upper.y()-y0_)/resolution_));
    CorridorCheck out;
    for(int y=y0;y<=y1;++y)for(int x=x0;x<=x1;++x){
        Eigen::Vector2d p(x0_+(x+.5)*resolution_,y0_+(y+.5)*resolution_),delta=p-origin.head<2>();
        if(delta.dot(f)<near-reserve||delta.dot(f)>far+reserve||std::abs(delta.dot(l))>width+reserve)continue;
        ++out.checked_cells;out.blocked_point={p.x(),p.y(),ground};
        auto sample=surface(p.x(),p.y(),now);
        if(!sample.valid||sample.age>age){out.reason="unknown_or_stale_support";return out;}
        out.blocked_point.z()=sample.height;
        if(sample.roughness>.04||std::abs(sample.height-ground)>.035){out.reason="nonflat_or_obstructed_body_corridor";return out;}
    }
    out.valid=out.checked_cells>0;out.reason=out.valid?"observed_full_body_flat_corridor":"empty_corridor";return out;
}
NavigationPath NavigationMap::plan(const Eigen::Vector3d& start,const Eigen::Vector3d& goal,double now,double radius,double max_step)const{
    if(!start.allFinite()||!goal.allFinite()||radius<0||max_step<=0)throw std::invalid_argument("path input");
    NavigationPath out;int begin=index(start.x(),start.y()),end=index(goal.x(),goal.y());if(begin<0||end<0)return out;
    if(!traversable(begin,now,radius,start.z())){
        double best=INFINITY;int closest=-1,n=std::ceil(.3/resolution_);
        for(int y=-n;y<=n;++y)for(int x=-n;x<=n;++x){
            int xx=begin%width_+x,yy=begin/width_+y;if(xx<0||yy<0||xx>=width_||yy>=height_)continue;
            int i=yy*width_+xx;double d=x*x+y*y;
            if(d<best&&traversable(i,now,radius,start.z())){best=d;closest=i;}
        }if(closest<0)return out;begin=closest;
    }
    if(!traversable(end,now,radius,goal.z()))return out;
    std::vector<double> cost(cells_.size(),INFINITY);std::vector<int> parent(cells_.size(),-1);
    using Node=std::pair<double,int>;std::priority_queue<Node,std::vector<Node>,std::greater<Node>> queue;
    auto heuristic=[&](int i){return std::hypot(i%width_-end%width_,i/width_-end/width_);};
    cost[begin]=0;queue.push({heuristic(begin),begin});std::vector<bool> closed(cells_.size(),false);
    while(!queue.empty()){
        auto [value,i]=queue.top();queue.pop();(void)value;if(closed[i])continue;closed[i]=true;++out.expanded;
        if(i==end)break;int x=i%width_,y=i/width_;
        for(int dy=-1;dy<=1;++dy)for(int dx=-1;dx<=1;++dx){
            if(dx==0&&dy==0)continue;int xx=x+dx,yy=y+dy;if(xx<0||yy<0||xx>=width_||yy>=height_)continue;
            int j=yy*width_+xx;double dz=std::abs(cells_[j].height-cells_[i].height);
            if(dz>max_step||!traversable(j,now,radius,cells_[i].height))continue;
            if(dx&&dy&&(!traversable(y*width_+xx,now,radius,cells_[i].height)||!traversable(yy*width_+x,now,radius,cells_[i].height)))continue;
            double next=cost[i]+std::hypot(dx,dy)+dz/resolution_*.5+cells_[j].roughness*10;
            if(next<cost[j]){cost[j]=next;parent[j]=i;queue.push({next+heuristic(j),j});}
        }
    }
    if(!closed[end])return out;
    for(int i=end;i>=0;i=parent[i]){out.points.push_back({x0_+(i%width_+.5)*resolution_,y0_+(i/width_+.5)*resolution_,cells_[i].height});if(i==begin)break;}
    std::reverse(out.points.begin(),out.points.end());out.valid=true;return out;
}
Foothold NavigationMap::foothold(const Eigen::Vector3d& desired,double now,double radius,double length,double width,double yaw,const Eigen::MatrixXd& faces,double height_tolerance,double maximum_age)const{
    if(!desired.allFinite()||!std::isfinite(now)||!std::isfinite(yaw)||!std::isfinite(radius)||!std::isfinite(length)||!std::isfinite(width)||radius<0||length<=0||width<=0)
        throw std::invalid_argument("oriented foothold schema");
    if(faces.cols()!=3||!faces.allFinite()||!std::isfinite(height_tolerance)||height_tolerance<=0||!std::isfinite(maximum_age)||maximum_age<=0||maximum_age>30.)throw std::invalid_argument("foothold reachable halfspaces/observation age");
    Foothold best;best.cost=INFINITY;int center=index(desired.x(),desired.y());if(center<0)return best;
    double cs=std::cos(yaw),sn=std::sin(yaw);
    int n=std::ceil(radius/resolution_),lx=std::ceil((std::abs(cs)*length+std::abs(sn)*width)*.5/resolution_),
        ly=std::ceil((std::abs(sn)*length+std::abs(cs)*width)*.5/resolution_);
    bool exact=radius==0.;if(exact){++lx;++ly;}
    for(int dy=-n;dy<=n;++dy)for(int dx=-n;dx<=n;++dx){
        int x=center%width_+dx,y=center/width_+dy;if(x-lx<0||x+lx>=width_||y-ly<0||y+ly>=height_)continue;
        Eigen::Vector2d center_xy(x0_+(x+.5)*resolution_,y0_+(y+.5)*resolution_);
        if(exact)center_xy=desired.head<2>();
        if(faces.rows()&&((faces.leftCols(2)*center_xy-faces.col(2)).array()>1e-9).any())continue;
        int count=0,total=0;double lo=INFINITY,hi=-INFINITY,height=0;
        for(int sy=-ly;sy<=ly;++sy)for(int sx=-lx;sx<=lx;++sx){
            if(exact){
                double px=x0_+(x+sx+.5)*resolution_-center_xy.x(),py=y0_+(y+sy+.5)*resolution_-center_xy.y();
                double u=cs*px+sn*py,v=-sn*px+cs*py,padding=.5*resolution_*(std::abs(cs)+std::abs(sn));
                if(std::abs(u)>length*.5+padding||std::abs(v)>width*.5+padding)continue;
            }else if(std::abs(yaw)>1e-12){double u=(cs*sx+sn*sy)*resolution_,v=(-sn*sx+cs*sy)*resolution_;
                if(std::abs(u)>length*.5+resolution_*.5||std::abs(v)>width*.5+resolution_*.5)continue;}
            ++total;const auto& c=cells_[(y+sy)*width_+x+sx];
            if(c.count>=2&&!c.contact_prior&&now-c.timestamp>=0&&now-c.timestamp<maximum_age&&c.roughness<.025){
                ++count;lo=std::min(lo,double(c.height));hi=std::max(hi,double(c.height));height+=c.height;
            }
        }
        double fraction=double(count)/total;
        if(fraction<.88||hi-lo>.025||!count||std::abs(height/count-desired.z())>height_tolerance)continue;
        double cost=(dx*dx+dy*dy)*resolution_*resolution_+5*(hi-lo)*(hi-lo);
        if(cost<best.cost){best.valid=true;best.position={center_xy.x(),center_xy.y(),height/count};
            best.roughness=hi-lo;best.support_fraction=fraction;best.cost=cost;}
    }return best;
}
Eigen::MatrixXd NavigationMap::export_cells(double now)const{
    int count=0;for(const auto& c:cells_)if(c.count>=2&&!c.contact_prior&&now>=c.timestamp&&now-c.timestamp<=4)++count;
    Eigen::MatrixXd result(count,7);int row=0;
    for(int i=0;i<int(cells_.size());++i){const auto& c=cells_[i];if(c.count<2||c.contact_prior||now<c.timestamp||now-c.timestamp>4)continue;
        result.row(row++)<<x0_+(i%width_+.5)*resolution_,y0_+(i/width_+.5)*resolution_,c.height,c.maximum,c.roughness,c.count,now-c.timestamp;
    }return result;
}
Eigen::Vector3d NavigationMap::frontier(const Eigen::Vector3d& start,double now,const Eigen::Vector3d& heading,double radius)const{
    if(!start.allFinite()||!heading.allFinite()||heading.head<2>().norm()<1e-6||!std::isfinite(now)
       ||!std::isfinite(radius)||radius<0||radius>1.5)throw std::invalid_argument("frontier heading/time/radius");
    // Visible but disconnected surfaces (e.g. a pillar top across unknown
    // space) are not exploration goals. Use the same observed adjacency and
    // height limits as the actual path planner.
    int seed=index(start.x(),start.y());double nearest=INFINITY;int found=-1;
    if(seed>=0){int r=std::ceil(.3/resolution_);
        for(int dy=-r;dy<=r;++dy)for(int dx=-r;dx<=r;++dx){
            int x=seed%width_+dx,y=seed/width_+dy;if(x<0||x>=width_||y<0||y>=height_)continue;
            int i=y*width_+x;double d=dx*dx+dy*dy;
            if(d<nearest&&traversable(i,now,radius,start.z())){nearest=d;found=i;}
        }}
    if(found<0)return start;
    std::vector<unsigned char> reachable(cells_.size(),0);std::queue<int> pending;
    reachable[found]=1;pending.push(found);
    while(!pending.empty()){
        int i=pending.front();pending.pop();
        for(int delta:{-1,1,-width_,width_}){int j=i+delta;
            if(j<0||j>=int(cells_.size())||std::abs(j%width_-i%width_)+std::abs(j/width_-i/width_)!=1||reachable[j])continue;
            Eigen::Vector2d xy(x0_+(j%width_+.5)*resolution_,y0_+(j/width_+.5)*resolution_);
            if((xy-start.head<2>()).norm()>2.||std::abs(cells_[j].height-cells_[i].height)>.22
                ||!traversable(j,now,radius,cells_[i].height))continue;
            reachable[j]=1;pending.push(j);
        }
    }
    double score=-INFINITY;Eigen::Vector3d best=start;
    for(int i=width_+1;i<int(cells_.size())-width_-1;++i){
        int x=i%width_,y=i/width_;const auto& c=cells_[i];if(!reachable[i]||x==0||x==width_-1||c.count<2||c.contact_prior||now-c.timestamp>2)continue;
        Eigen::Vector3d point(x0_+(x+.5)*resolution_,y0_+(y+.5)*resolution_,c.height);
        double d=(point.head<2>()-start.head<2>()).norm();if(d<.4||d>1.8||!traversable(i,now,radius,c.height))continue;
        int unknown=0;for(int j:{i-1,i+1,i-width_,i+width_})if(cells_[j].count<2)++unknown;
        Eigen::Vector2d direction=heading.head<2>().normalized();
        Eigen::Vector2d delta=point.head<2>()-start.head<2>();
        double forward=direction.dot(delta),lateral=std::abs(direction.x()*delta.y()-direction.y()*delta.x());
        double candidate=.08*unknown+forward-.3*lateral-.2*d;
        // A fully observed local window may have its unknown boundary farther
        // than the bounded planning horizon. Use an observed forward subgoal
        // in that case, rather than returning the robot's own position forever.
        if(candidate>score){score=candidate;best=point;}
    }return best;
}
Detection detect_red_object(const unsigned char* rgb,std::size_t rs,const float* depth,std::size_t ds,
 int w,int h,const Eigen::Matrix3d& K,const Eigen::Matrix4d& T){
    return detect_color_object(rgb,rs,depth,ds,w,h,K,T,0);
}
Detection detect_color_object(const unsigned char* rgb,std::size_t rs,const float* depth,std::size_t ds,
 int w,int h,const Eigen::Matrix3d& K,const Eigen::Matrix4d& T,int color){
    if(color<0||color>2)throw std::invalid_argument("semantic color must be RGB channel 0,1,2");
    Detection out;std::vector<unsigned char> mask(std::size_t(w)*h,0),seen(mask.size(),0);
    for(int y=0;y<h;++y)for(int x=0;x<w;++x){const auto* p=rgb+y*rs+3*x;
        mask[y*w+x]=(p[color]>80&&p[color]>1.6*p[(color+1)%3]&&p[color]>1.6*p[(color+2)%3]);}
    int best=0;std::vector<int> pixels;
    for(int start=0;start<w*h;++start)if(mask[start]&&!seen[start]){
        std::vector<int> component{start};seen[start]=1;
        for(std::size_t k=0;k<component.size();++k){int i=component[k],x=i%w,y=i/w;
            for(auto delta:{-w,w,-1,1}){int j=i+delta;
                if(j<0||j>=w*h||std::abs(j%w-x)+std::abs(j/w-y)!=1||seen[j]||!mask[j])continue;
                seen[j]=1;component.push_back(j);
            }}
        if(int(component.size())>best){best=int(component.size());pixels=std::move(component);}
    }
    if(best<35)return out;std::vector<Eigen::Vector3d> cloud;out.box={w,h,0,0};
    for(int i:pixels){int x=i%w,y=i/w;float z=*reinterpret_cast<const float*>(reinterpret_cast<const char*>(depth)+y*ds+x*sizeof(float));
        if(!std::isfinite(z)||z<.08||z>15)continue;
        Eigen::Vector4d p((x-K(0,2))*z/K(0,0),(y-K(1,2))*z/K(1,1),z,1);
        cloud.push_back((T*p).head<3>());out.box[0]=std::min(out.box[0],x);out.box[1]=std::min(out.box[1],y);
        out.box[2]=std::max(out.box[2],x);out.box[3]=std::max(out.box[3],y);
    }
    if(cloud.size()<25)return out;
    Eigen::Vector3d lo=cloud[0],hi=cloud[0],mean=Eigen::Vector3d::Zero();
    for(const auto& p:cloud){lo=lo.cwiseMin(p);hi=hi.cwiseMax(p);mean+=p;}mean/=cloud.size();
    out.position=mean;out.extent=hi-lo;out.confidence=std::min(1.,cloud.size()/150.);
    out.valid=out.extent.maxCoeff()<.5;return out;
}
}
