#include "visual/perception.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <stdexcept>
#include <tuple>
namespace visual {
static float nan(){return std::numeric_limits<float>::quiet_NaN();}
static bool valid(float d,const Camera& c){return std::isfinite(d)&&d>=c.min_depth&&d<=c.max_depth;}
void validate(const Camera& c,const Grid& g,const std::array<float,16>& t){
    const float p[]={c.fx,c.fy,c.cx,c.cy,c.min_depth,c.max_depth,g.x0,g.y0,g.resolution};
    for(float v:p)if(!std::isfinite(v))throw std::invalid_argument("non-finite calibration/grid");
    if(c.fx<=0||c.fy<=0||c.min_depth<=0||c.max_depth<=c.min_depth||g.resolution<=0
       ||g.width<=0||g.height<=0||int64_t(g.width)*g.height>10000000)
        throw std::invalid_argument("invalid calibration/grid dimensions");
    for(float v:t)if(!std::isfinite(v))throw std::invalid_argument("non-finite transform");
    if(std::abs(t[12])+std::abs(t[13])+std::abs(t[14])+std::abs(t[15]-1)>1e-5f)
        throw std::invalid_argument("transform last row");
    for(int a=0;a<3;++a)for(int b=0;b<3;++b){
        float dot=0;for(int k=0;k<3;++k)dot+=t[a*4+k]*t[b*4+k];
        if(std::abs(dot-(a==b?1.f:0.f))>1e-4f)throw std::invalid_argument("rotation not orthonormal");
    }
    float det=t[0]*(t[5]*t[10]-t[6]*t[9])-t[1]*(t[4]*t[10]-t[6]*t[8])+t[2]*(t[4]*t[9]-t[5]*t[8]);
    if(det<.999f)throw std::invalid_argument("reflection transform");
}
std::vector<Point> project(const float *d,int w,int h,std::size_t stride,const Camera& c,
                          const std::array<float,16>& t,bool median){
    if(!d||w<=0||h<=0||stride<std::size_t(w)*sizeof(float)||stride%sizeof(float)
       ||int64_t(w)*h>20000000)throw std::invalid_argument("depth shape/stride");
    validate(c,Grid{0,0,1,1,1},t);
    std::vector<Point> p(std::size_t(w)*h,{nan(),nan(),nan()});
    auto at=[&](int x,int y){return d[std::size_t(y)*stride/sizeof(float)+x];};
    for(int y=0;y<h;++y)for(int x=0;x<w;++x){
        float z=at(x,y);
        if(!valid(z,c))continue;
        if(median){
            float values[9];int n=0;
            for(int j=std::max(0,y-1);j<=std::min(h-1,y+1);++j)
                for(int i=std::max(0,x-1);i<=std::min(w-1,x+1);++i)
                    if(valid(at(i,j),c))values[n++]=at(i,j);
            for(int j=1;j<n;++j){float v=values[j];int k=j-1;
                while(k>=0&&values[k]>v){values[k+1]=values[k];--k;}values[k+1]=v;}
            z=values[n/2];
        }
        float rx=(x-c.cx)/c.fx,ry=(y-c.cy)/c.fy;
        if(c.radial)z/=std::sqrt(rx*rx+ry*ry+1);
        float v[3]={rx*z,ry*z,z};
        p[std::size_t(y)*w+x]={
            t[0]*v[0]+t[1]*v[1]+t[2]*v[2]+t[3],
            t[4]*v[0]+t[5]*v[1]+t[6]*v[2]+t[7],
            t[8]*v[0]+t[9]*v[1]+t[10]*v[2]+t[11]};
    }return p;
}
std::vector<Point> voxel_filter(const std::vector<Point>& points,float size){
    if(!std::isfinite(size)||size<=0)throw std::invalid_argument("voxel size");
    struct Sum{double x=0,y=0,z=0;uint64_t n=0;};
    std::map<std::tuple<int64_t,int64_t,int64_t>,Sum> cells;
    for(auto p:points){
        if(!std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.z))continue;
        double x=std::floor(double(p.x)/size),y=std::floor(double(p.y)/size),z=std::floor(double(p.z)/size);
        if(std::max({std::abs(x),std::abs(y),std::abs(z)})>1e15)throw std::invalid_argument("voxel index overflow");
        auto &s=cells[{int64_t(x),int64_t(y),int64_t(z)}];s.x+=p.x;s.y+=p.y;s.z+=p.z;++s.n;
    }
    std::vector<Point> out;out.reserve(cells.size());
    for(const auto &entry:cells){auto s=entry.second;out.push_back({float(s.x/s.n),float(s.y/s.n),float(s.z/s.n)});}
    return out;
}
Terrain terrain(const std::vector<Point>& points,const Grid& g,float rough,float slope_limit){
    validate(Camera{1,1,0,0,.1,10,false},g,{1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1});
    if(!std::isfinite(rough)||!std::isfinite(slope_limit)||rough<0||slope_limit<0)
        throw std::invalid_argument("terrain thresholds");
    const std::size_t n=std::size_t(g.width)*g.height;
    Terrain m;m.minimum.assign(n,INFINITY);m.maximum.assign(n,-INFINITY);m.mean.assign(n,0);
    m.count.assign(n,0);m.roughness.assign(n,nan());m.slope.assign(n,nan());m.traversable.assign(n,0);
    for(auto p:points){
        if(!std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.z))continue;
        float x=(p.x-g.x0)/g.resolution,y=(p.y-g.y0)/g.resolution;
        if(x<0||y<0||x>=g.width||y>=g.height)continue;
        auto i=std::size_t(int(y))*g.width+int(x);
        m.minimum[i]=std::min(m.minimum[i],p.z);m.maximum[i]=std::max(m.maximum[i],p.z);
        m.mean[i]+=p.z;++m.count[i];
    }
    for(std::size_t i=0;i<n;++i)
        if(m.count[i]){m.mean[i]/=m.count[i];m.roughness[i]=m.maximum[i]-m.minimum[i];}
        else m.mean[i]=m.minimum[i]=m.maximum[i]=nan();
    for(int y=1;y<g.height-1;++y)for(int x=1;x<g.width-1;++x){
        auto i=std::size_t(y)*g.width+x;
        if(!m.count[i]||!m.count[i-1]||!m.count[i+1]||!m.count[i-g.width]||!m.count[i+g.width])continue;
        float dx=(m.mean[i+1]-m.mean[i-1])/(2*g.resolution),dy=(m.mean[i+g.width]-m.mean[i-g.width])/(2*g.resolution);
        m.slope[i]=std::atan(std::sqrt(dx*dx+dy*dy));
        m.traversable[i]=(m.roughness[i]<=rough&&m.slope[i]<=slope_limit);
    }return m;
}
}
