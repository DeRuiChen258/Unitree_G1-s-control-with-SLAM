#include "visual/perception.hpp"
#include "visual/vo.hpp"
#include <pybind11/pybind11.h>
#include <pybind11/numpy.h>
#include <pybind11/stl.h>
#include <cstring>
#include <memory>
namespace py=pybind11;
using namespace visual;
static py::buffer_info depth_info(const py::array& a){
    auto b=a.request();
    if(!a.dtype().is(py::dtype::of<float>())||b.ndim!=2||b.shape[0]<=0||b.shape[1]<=0
       ||b.shape[0]>20000000||b.shape[1]>20000000||b.shape[0]*b.shape[1]>20000000
       ||b.strides[1]!=sizeof(float)||b.strides[0]<b.shape[1]*ssize_t(sizeof(float)))
        throw std::invalid_argument("expected nonempty float32 HxW, dense columns, positive row stride");
    return b;
}
static py::array_t<float> points_array(const std::vector<Point>& p){
    static_assert(sizeof(Point)==3*sizeof(float));
    py::array_t<float> a({py::ssize_t(p.size()),py::ssize_t(3)});
    if(!p.empty())std::memcpy(a.mutable_data(),p.data(),p.size()*sizeof(Point));return a;
}
template<class T>static py::array_t<T> matrix(const std::vector<T>& v,const Grid& g){
    py::array_t<T> a({g.height,g.width});std::memcpy(a.mutable_data(),v.data(),v.size()*sizeof(T));return a;
}
static py::dict output(const std::vector<Point>& p,const Terrain& t,Grid g){
    py::dict d;d["points"]=points_array(p);d["minimum"]=matrix(t.minimum,g);
    d["maximum"]=matrix(t.maximum,g);d["mean"]=matrix(t.mean,g);d["roughness"]=matrix(t.roughness,g);
    d["slope"]=matrix(t.slope,g);d["count"]=matrix(t.count,g);d["traversable"]=matrix(t.traversable,g);return d;
}
static std::vector<Point> point_vector(const py::array& a){
    if(!a.dtype().is(py::dtype::of<float>())||a.ndim()!=2||a.shape(1)!=3||a.shape(0)>20000000)
        throw std::invalid_argument("expected float32 Nx3");
    auto b=a.request();std::vector<Point> p(b.shape[0]);
    for(py::ssize_t i=0;i<b.shape[0];++i){
        float xyz[3];
        for(int j=0;j<3;++j)std::memcpy(xyz+j,static_cast<char*>(b.ptr)+i*b.strides[0]+j*b.strides[1],sizeof(float));
        p[i]={xyz[0],xyz[1],xyz[2]};
    }return p;
}
#ifdef VISUAL_WITH_CUDA
struct PyGpu {
    int w,h;Grid g;GpuPipeline pipeline;
    PyGpu(int width,int height,Grid grid):w(width),h(height),g(grid),pipeline(width,height,grid){}
    py::dict run(const py::array& a,Camera c,std::array<float,16> t,bool median,float r,float s){
        auto b=depth_info(a);
        if(b.shape[0]!=h||b.shape[1]!=w)throw std::invalid_argument("GPU context image shape mismatch");
        std::pair<std::vector<Point>,Terrain> result;
        {py::gil_scoped_release release;result=pipeline.run(static_cast<float*>(b.ptr),b.strides[0],c,t,median,r,s);}
        auto out=output(result.first,result.second,g);out["kernel_ms"]=pipeline.kernel_ms();return out;
    }
};
#endif
PYBIND11_MODULE(visual_native,m){
    m.attr("abi_version")=1;
    m.attr("opencv_version")=CV_VERSION;
    py::class_<Camera>(m,"Camera").def(py::init<float,float,float,float,float,float,bool>());
    py::class_<Grid>(m,"Grid").def(py::init<float,float,float,int,int>());
    m.def("pipeline_cpu",[](const py::array& a,Camera c,Grid g,std::array<float,16> t,bool median,float r,float s){
        auto b=depth_info(a);validate(c,g,t);std::vector<Point> p;Terrain terrain_map;
        {py::gil_scoped_release release;p=project(static_cast<float*>(b.ptr),b.shape[1],b.shape[0],b.strides[0],c,t,median);
         terrain_map=terrain(p,g,r,s);}
        return output(p,terrain_map,g);
    },py::arg("depth"),py::arg("camera"),py::arg("grid"),py::arg("transform"),py::arg("median")=true,
      py::arg("max_roughness")=.04f,py::arg("max_slope")=.3f);
    m.def("voxel_cpu",[](const py::array& a,float size){return points_array(voxel_filter(point_vector(a),size));});
    py::class_<RgbdVo>(m,"RgbdVo").def(py::init<double,double,double,double>()).def("reset",&RgbdVo::reset)
        .def("track",[](RgbdVo& vo,const py::array& rgb,const py::array& depth,double timestamp){
            auto d=depth_info(depth);auto r=rgb.request();
            if(!rgb.dtype().is(py::dtype::of<uint8_t>())||r.ndim!=3||r.shape[0]!=d.shape[0]
               ||r.shape[1]!=d.shape[1]||r.shape[2]!=3||r.strides[2]!=1||r.strides[1]!=3||r.strides[0]<3*r.shape[1])
                throw std::invalid_argument("expected uint8 RGB HxWx3");
            cv::Mat image(r.shape[0],r.shape[1],CV_8UC3,r.ptr,r.strides[0]);
            cv::Mat dep(d.shape[0],d.shape[1],CV_32FC1,d.ptr,d.strides[0]);VoResult result;
            {py::gil_scoped_release release;result=vo.track(image,dep,timestamp);}
            py::dict out;out["status"]=result.status;out["valid"]=result.valid;out["features"]=result.features;
            out["matches"]=result.matches;out["inliers"]=result.inliers;out["timestamp"]=timestamp;
            py::array_t<double> pose({4,4});std::memcpy(pose.mutable_data(),result.T_odom_camera.val,16*sizeof(double));
            out["T_odom_camera"]=pose;return out;
        });
#ifdef VISUAL_WITH_CUDA
    m.attr("cuda_compiled")=true;
    py::class_<PyGpu>(m,"GpuPipeline").def(py::init<int,int,Grid>())
        .def("run",&PyGpu::run,py::arg("depth"),py::arg("camera"),py::arg("transform"),
             py::arg("median")=true,py::arg("max_roughness")=.04f,py::arg("max_slope")=.3f);
    py::class_<GpuVoxels>(m,"GpuVoxels").def(py::init<int,std::array<float,3>,float,std::array<int,3>>())
        .def("run",[](GpuVoxels& voxels,const py::array& a){
            auto points=point_vector(a);std::pair<std::vector<Point>,std::vector<uint32_t>> out;
            {py::gil_scoped_release release;out=voxels.run(points);}
            py::dict d;d["points"]=points_array(out.first);py::array_t<uint32_t> count(out.second.size());
            std::memcpy(count.mutable_data(),out.second.data(),out.second.size()*sizeof(uint32_t));d["count"]=count;return d;
        });
#else
    m.attr("cuda_compiled")=false;
#endif
}
