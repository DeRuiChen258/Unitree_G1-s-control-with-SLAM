#include "visual/perception.hpp"
#include <cuda_runtime.h>
#include <cmath>
#include <stdexcept>
#include <string>
namespace visual {
static void check(cudaError_t e){if(e!=cudaSuccess)throw std::runtime_error(cudaGetErrorString(e));}
__device__ bool depth_valid(float z,Camera c){return isfinite(z)&&z>=c.min_depth&&z<=c.max_depth;}
struct Transform {float a[16];};
__global__ void projection(const float* d,int w,int h,Camera c,Transform t,bool median,Point* p){
    int i=blockIdx.x*blockDim.x+threadIdx.x;if(i>=w*h)return;
    int x=i%w,y=i/w;float z=d[i];Point q={NAN,NAN,NAN};
    if(!depth_valid(z,c)){p[i]=q;return;}
    if(median){
        float a[9];int n=0;
        for(int yy=max(0,y-1);yy<=min(h-1,y+1);++yy)
            for(int xx=max(0,x-1);xx<=min(w-1,x+1);++xx)
                if(depth_valid(d[yy*w+xx],c))a[n++]=d[yy*w+xx];
        for(int j=1;j<n;++j){float v=a[j];int k=j-1;while(k>=0&&a[k]>v){a[k+1]=a[k];--k;}a[k+1]=v;}
        z=a[n/2];
    }
    float rx=(x-c.cx)/c.fx,ry=(y-c.cy)/c.fy;
    if(c.radial)z/=sqrtf(1+rx*rx+ry*ry);
    float xx=rx*z,yy=ry*z;
    q.x=t.a[0]*xx+t.a[1]*yy+t.a[2]*z+t.a[3];
    q.y=t.a[4]*xx+t.a[5]*yy+t.a[6]*z+t.a[7];
    q.z=t.a[8]*xx+t.a[9]*yy+t.a[10]*z+t.a[11];p[i]=q;
}
__device__ void min_float(float* address,float v){
    auto a=reinterpret_cast<unsigned int*>(address);unsigned int old=atomicCAS(a,0u,0u),assumed;
    do{assumed=old;old=atomicCAS(a,assumed,__float_as_uint(fminf(v,__uint_as_float(assumed))));}while(old!=assumed);
}
__device__ void max_float(float* address,float v){
    auto a=reinterpret_cast<unsigned int*>(address);unsigned int old=atomicCAS(a,0u,0u),assumed;
    do{assumed=old;old=atomicCAS(a,assumed,__float_as_uint(fmaxf(v,__uint_as_float(assumed))));}while(old!=assumed);
}
__global__ void init_map(int n,float* lo,float* hi,float* mean,uint32_t* count){
    int i=blockIdx.x*blockDim.x+threadIdx.x;if(i>=n)return;
    lo[i]=INFINITY;hi[i]=-INFINITY;mean[i]=0;count[i]=0;
}
__global__ void accumulate(const Point* p,int n,Grid g,float* lo,float* hi,float* sum,uint32_t* count){
    int i=blockIdx.x*blockDim.x+threadIdx.x;if(i>=n)return;Point q=p[i];
    if(!isfinite(q.x)||!isfinite(q.y)||!isfinite(q.z))return;
    float x=(q.x-g.x0)/g.resolution,y=(q.y-g.y0)/g.resolution;
    if(x<0||y<0||x>=g.width||y>=g.height)return;
    int j=int(y)*g.width+int(x);
    min_float(lo+j,q.z);max_float(hi+j,q.z);atomicAdd(sum+j,q.z);atomicAdd(count+j,1u);
}
__global__ void finalize(int n,float* lo,float* hi,float* mean,float* rough,const uint32_t* count){
    int i=blockIdx.x*blockDim.x+threadIdx.x;if(i>=n)return;
    if(count[i]){mean[i]/=count[i];rough[i]=hi[i]-lo[i];}
    else lo[i]=hi[i]=mean[i]=rough[i]=NAN;
}
__global__ void traversability(Grid g,const float* mean,const float* rough,const uint32_t* count,
                              float limit_r,float limit_s,float* slope,uint8_t* walk){
    int i=blockIdx.x*blockDim.x+threadIdx.x;if(i>=g.width*g.height)return;
    slope[i]=NAN;walk[i]=0;int x=i%g.width,y=i/g.width;
    if(x==0||y==0||x==g.width-1||y==g.height-1||!count[i]||!count[i-1]
       ||!count[i+1]||!count[i-g.width]||!count[i+g.width])return;
    float dx=(mean[i+1]-mean[i-1])/(2*g.resolution),dy=(mean[i+g.width]-mean[i-g.width])/(2*g.resolution);
    slope[i]=atanf(sqrtf(dx*dx+dy*dy));walk[i]=(rough[i]<=limit_r&&slope[i]<=limit_s);
}
struct GpuPipeline::Impl {
    int w,h;Grid grid;float* depth=nullptr;Point* points=nullptr;
    float *lo=nullptr,*hi=nullptr,*mean=nullptr,*rough=nullptr,*slope=nullptr;
    uint32_t* count=nullptr;uint8_t* walk=nullptr;
    cudaStream_t stream=nullptr;cudaEvent_t start=nullptr,stop=nullptr;float ms=0;
    ~Impl(){
        if(stream)cudaStreamSynchronize(stream);
        cudaFree(depth);cudaFree(points);cudaFree(lo);cudaFree(hi);cudaFree(mean);cudaFree(rough);
        cudaFree(slope);cudaFree(count);cudaFree(walk);
        if(start)cudaEventDestroy(start);if(stop)cudaEventDestroy(stop);if(stream)cudaStreamDestroy(stream);
    }
};
GpuPipeline::GpuPipeline(int w,int h,Grid g):impl_(nullptr){
    validate(Camera{1,1,0,0,.1,10,false},g,{1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1});
    if(w<=0||h<=0||int64_t(w)*h>20000000)throw std::invalid_argument("GPU image dimensions");
    auto p=new Impl;p->w=w;p->h=h;p->grid=g;
    try{
        check(cudaStreamCreateWithFlags(&p->stream,cudaStreamNonBlocking));check(cudaEventCreate(&p->start));check(cudaEventCreate(&p->stop));
        std::size_t n=std::size_t(w)*h,m=std::size_t(g.width)*g.height;
        check(cudaMalloc(&p->depth,n*sizeof(float)));check(cudaMalloc(&p->points,n*sizeof(Point)));
        for(float** a:{&p->lo,&p->hi,&p->mean,&p->rough,&p->slope})check(cudaMalloc(a,m*sizeof(float)));
        check(cudaMalloc(&p->count,m*sizeof(uint32_t)));check(cudaMalloc(&p->walk,m));
    }catch(...){delete p;throw;}impl_=p;
}
GpuPipeline::~GpuPipeline(){delete impl_;}
float GpuPipeline::kernel_ms()const{return impl_->ms;}
std::pair<std::vector<Point>,Terrain> GpuPipeline::run(const float* depth,std::size_t stride,const Camera& c,
                             const std::array<float,16>& t,bool median,float r,float s){
    auto p=impl_;validate(c,p->grid,t);
    if(!depth||stride<std::size_t(p->w)*sizeof(float)||stride%sizeof(float)
       ||!std::isfinite(r)||!std::isfinite(s)||r<0||s<0)throw std::invalid_argument("GPU stride/threshold");
    int n=p->w*p->h,m=p->grid.width*p->grid.height;
    check(cudaMemcpy2DAsync(p->depth,p->w*sizeof(float),depth,stride,p->w*sizeof(float),p->h,cudaMemcpyHostToDevice,p->stream));
    check(cudaEventRecord(p->start,p->stream));
    Transform transform;for(int i=0;i<16;++i)transform.a[i]=t[i];
    projection<<<(n+255)/256,256,0,p->stream>>>(p->depth,p->w,p->h,c,transform,median,p->points);
    init_map<<<(m+255)/256,256,0,p->stream>>>(m,p->lo,p->hi,p->mean,p->count);
    accumulate<<<(n+255)/256,256,0,p->stream>>>(p->points,n,p->grid,p->lo,p->hi,p->mean,p->count);
    finalize<<<(m+255)/256,256,0,p->stream>>>(m,p->lo,p->hi,p->mean,p->rough,p->count);
    traversability<<<(m+255)/256,256,0,p->stream>>>(p->grid,p->mean,p->rough,p->count,r,s,p->slope,p->walk);
    check(cudaGetLastError());check(cudaEventRecord(p->stop,p->stream));
    std::vector<Point> points(n);Terrain out;
    out.minimum.resize(m);out.maximum.resize(m);out.mean.resize(m);out.roughness.resize(m);out.slope.resize(m);
    out.count.resize(m);out.traversable.resize(m);
    check(cudaMemcpyAsync(points.data(),p->points,n*sizeof(Point),cudaMemcpyDeviceToHost,p->stream));
    auto copy=[&](auto& dst,auto src){check(cudaMemcpyAsync(dst.data(),src,dst.size()*sizeof(dst[0]),cudaMemcpyDeviceToHost,p->stream));};
    copy(out.minimum,p->lo);copy(out.maximum,p->hi);copy(out.mean,p->mean);copy(out.roughness,p->rough);
    copy(out.slope,p->slope);copy(out.count,p->count);copy(out.traversable,p->walk);
    check(cudaStreamSynchronize(p->stream));check(cudaEventElapsedTime(&p->ms,p->start,p->stop));
    return {std::move(points),std::move(out)};
}
struct VoxelSpec {float x,y,z,size;int nx,ny,nz;};
__global__ void clear_voxels(Point* sum,uint32_t* count,int n){
    int i=blockIdx.x*blockDim.x+threadIdx.x;if(i<n){sum[i]={0,0,0};count[i]=0;}
}
__global__ void voxel_accumulate(const Point* points,int n,VoxelSpec g,Point* sum,uint32_t* count){
    int i=blockIdx.x*blockDim.x+threadIdx.x;if(i>=n)return;Point p=points[i];
    if(!isfinite(p.x)||!isfinite(p.y)||!isfinite(p.z))return;
    float x=(p.x-g.x)/g.size,y=(p.y-g.y)/g.size,z=(p.z-g.z)/g.size;
    if(x<0||y<0||z<0||x>=g.nx||y>=g.ny||z>=g.nz)return;
    int j=(int(x)*g.ny+int(y))*g.nz+int(z);
    atomicAdd(&sum[j].x,p.x);atomicAdd(&sum[j].y,p.y);atomicAdd(&sum[j].z,p.z);atomicAdd(count+j,1u);
}
__global__ void voxel_finalize(Point* sum,const uint32_t* count,int n){
    int i=blockIdx.x*blockDim.x+threadIdx.x;if(i>=n)return;
    if(count[i]){float r=1.f/count[i];sum[i].x*=r;sum[i].y*=r;sum[i].z*=r;}
    else sum[i]={NAN,NAN,NAN};
}
struct GpuVoxels::Impl {
    int capacity,n;VoxelSpec spec;Point *points=nullptr,*sum=nullptr;uint32_t* count=nullptr;
    cudaStream_t stream=nullptr;
    ~Impl(){if(stream)cudaStreamSynchronize(stream);cudaFree(points);cudaFree(sum);cudaFree(count);if(stream)cudaStreamDestroy(stream);}
};
GpuVoxels::GpuVoxels(int capacity,std::array<float,3> origin,float size,std::array<int,3> dims):impl_(nullptr){
    if(capacity<=0||capacity>20000000||!std::isfinite(size)||size<=0)
        throw std::invalid_argument("voxel capacity/size");
    int64_t total=1;
    for(int i=0;i<3;++i){
        if(!std::isfinite(origin[i])||dims[i]<=0||dims[i]>1000000)throw std::invalid_argument("voxel ROI");
        total*=dims[i];if(total>1000000)throw std::invalid_argument("voxel ROI exceeds capacity");
    }
    auto p=new Impl;p->capacity=capacity;p->n=int(total);p->spec={origin[0],origin[1],origin[2],size,dims[0],dims[1],dims[2]};
    try{
        check(cudaStreamCreateWithFlags(&p->stream,cudaStreamNonBlocking));
        check(cudaMalloc(&p->points,capacity*sizeof(Point)));check(cudaMalloc(&p->sum,p->n*sizeof(Point)));
        check(cudaMalloc(&p->count,p->n*sizeof(uint32_t)));
    }catch(...){delete p;throw;}impl_=p;
}
GpuVoxels::~GpuVoxels(){delete impl_;}
std::pair<std::vector<Point>,std::vector<uint32_t>> GpuVoxels::run(const std::vector<Point>& points){
    auto p=impl_;
    if(points.size()>std::size_t(p->capacity))throw std::invalid_argument("voxel point capacity exceeded");
    clear_voxels<<<(p->n+255)/256,256,0,p->stream>>>(p->sum,p->count,p->n);
    if(!points.empty()){
        check(cudaMemcpyAsync(p->points,points.data(),points.size()*sizeof(Point),cudaMemcpyHostToDevice,p->stream));
        voxel_accumulate<<<(points.size()+255)/256,256,0,p->stream>>>(p->points,int(points.size()),p->spec,p->sum,p->count);
    }
    voxel_finalize<<<(p->n+255)/256,256,0,p->stream>>>(p->sum,p->count,p->n);check(cudaGetLastError());
    std::vector<Point> out(p->n);std::vector<uint32_t> count(p->n);
    check(cudaMemcpyAsync(out.data(),p->sum,p->n*sizeof(Point),cudaMemcpyDeviceToHost,p->stream));
    check(cudaMemcpyAsync(count.data(),p->count,p->n*sizeof(uint32_t),cudaMemcpyDeviceToHost,p->stream));
    check(cudaStreamSynchronize(p->stream));return {std::move(out),std::move(count)};
}
}
