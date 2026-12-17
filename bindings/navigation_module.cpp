#include "visual/navigation.hpp"
#include "visual/terrain_edges.hpp"
#include "visual/free_space.hpp"
#include <pybind11/eigen.h>
#include <pybind11/numpy.h>
#include <pybind11/stl.h>
#include <limits>
#include <algorithm>
namespace py=pybind11;using namespace visual;
PYBIND11_MODULE(visual_navigation,m){
    py::class_<DepthPitchCorrection>(m,"DepthPitchCorrection")
      .def_readonly("valid",&DepthPitchCorrection::valid).def_readonly("delta_rad",&DepthPitchCorrection::delta_rad)
      .def_readonly("dispersion_rad",&DepthPitchCorrection::dispersion_rad).def_readonly("support_pixels",&DepthPitchCorrection::support_pixels)
      .def_readonly("measured_normal",&DepthPitchCorrection::measured_normal).def_readonly("transform",&DepthPitchCorrection::transform)
      .def_readonly("points",&DepthPitchCorrection::points);
    m.def("correct_stair_pitch",&correct_stair_pitch,py::arg("organized_points").noconvert(),py::arg("width"),py::arg("height"),py::arg("T_odom_optical"));
    m.def("depth_edges",&depth_edges,py::arg("organized_points").noconvert(),py::arg("width"),py::arg("height"),py::arg("viewing_forward"));
    py::class_<FreeSpaceCheck>(m,"FreeSpaceCheck").def_readonly("free",&FreeSpaceCheck::free).def_readonly("occupied",&FreeSpaceCheck::occupied)
      .def_readonly("rays",&FreeSpaceCheck::rays).def_readonly("camera_id",&FreeSpaceCheck::camera_id)
      .def_readonly("source_timestamp",&FreeSpaceCheck::source_timestamp).def_readonly("reason",&FreeSpaceCheck::reason);
    py::class_<DepthFreeSpace>(m,"DepthFreeSpace").def(py::init<>())
      .def("observe",[](DepthFreeSpace& self,int camera_id,const py::array& depth,const Eigen::Matrix3d& K,const Eigen::Matrix4d& T,double ts,std::uint64_t seq,double maximum_depth,double zero_miss_ray_range){
          auto b=depth.request();
          if(!depth.dtype().is(py::dtype::of<float>())||b.ndim!=2||b.shape[0]<2||b.shape[1]<2||b.shape[0]>2048||b.shape[1]>2048
             ||b.strides[1]!=4||b.strides[0]<4*b.shape[1])throw std::invalid_argument("depth free-space dtype/shape/stride");
          Eigen::Matrix<float,Eigen::Dynamic,Eigen::Dynamic,Eigen::RowMajor> owned(b.shape[0],b.shape[1]);
          for(int y=0;y<b.shape[0];++y)std::copy_n(reinterpret_cast<const float*>(static_cast<const char*>(b.ptr)+y*b.strides[0]),b.shape[1],owned.row(y).data());
          py::gil_scoped_release release;self.observe(camera_id,std::move(owned),K,T,ts,seq,maximum_depth,zero_miss_ray_range);
      },py::arg("camera_id"),py::arg("depth"),py::arg("intrinsics"),py::arg("T_odom_camera"),py::arg("timestamp"),py::arg("sequence"),py::arg("maximum_depth")=15.,py::arg("zero_miss_ray_range")=0.)
      .def("box",&DepthFreeSpace::box,py::arg("lower"),py::arg("upper"),py::arg("now"),py::arg("maximum_age")=.5,py::arg("clearance")=.01,py::call_guard<py::gil_scoped_release>());
    m.def("filter_self",[](const Eigen::Matrix<float,Eigen::Dynamic,3,Eigen::RowMajor>& points,const Eigen::MatrixXd& boxes){
        if(boxes.cols()!=15||!boxes.allFinite())throw std::invalid_argument("known-model OBB shape");
        Eigen::Matrix<float,Eigen::Dynamic,3,Eigen::RowMajor> out=points;
        {py::gil_scoped_release release;
         for(int i=0;i<out.rows();++i)if(out.row(i).allFinite())
            for(int j=0;j<boxes.rows();++j){
                Eigen::Matrix3d R;
                for(int r=0;r<3;++r)for(int c=0;c<3;++c)R(r,c)=boxes(j,3+3*r+c);
                Eigen::Vector3d local=R.transpose()*(out.row(i).cast<double>().transpose()-boxes.row(j).head<3>().transpose());
                if((local.array().abs()<=boxes.row(j).tail<3>().transpose().array()).all()){
                    out.row(i).setConstant(std::numeric_limits<float>::quiet_NaN());break;}
            }}
        return out;
    });
    py::class_<TerrainSample>(m,"TerrainSample").def_readonly("valid",&TerrainSample::valid)
      .def_readonly("height",&TerrainSample::height).def_readonly("roughness",&TerrainSample::roughness)
      .def_readonly("age",&TerrainSample::age).def_readonly("normal",&TerrainSample::normal);
    py::class_<NavigationPath>(m,"NavigationPath").def_readonly("valid",&NavigationPath::valid)
      .def_readonly("points",&NavigationPath::points).def_readonly("expanded",&NavigationPath::expanded);
    py::class_<Foothold>(m,"Foothold").def_readonly("valid",&Foothold::valid).def_readonly("position",&Foothold::position)
      .def_readonly("roughness",&Foothold::roughness).def_readonly("support_fraction",&Foothold::support_fraction).def_readonly("cost",&Foothold::cost);
    py::class_<Detection>(m,"Detection").def_readonly("valid",&Detection::valid).def_readonly("position",&Detection::position)
      .def_readonly("extent",&Detection::extent).def_readonly("confidence",&Detection::confidence).def_readonly("box",&Detection::box);
    py::class_<CorridorCheck>(m,"CorridorCheck").def_readonly("valid",&CorridorCheck::valid).def_readonly("checked_cells",&CorridorCheck::checked_cells)
      .def_readonly("reason",&CorridorCheck::reason).def_readonly("blocked_point",&CorridorCheck::blocked_point);
    py::class_<NavigationMap>(m,"NavigationMap").def(py::init<double,double,double,int,int>())
      // Keep the GIL while copying owned cells, as update() does. The camera
      // writer can then advance without changing a consumer's frame snapshot.
      .def("snapshot",[](const NavigationMap& map){return NavigationMap(map);})
      .def("update",&NavigationMap::update).def("contact_support",&NavigationMap::contact_support)
      .def("surface",&NavigationMap::surface).def("plan",&NavigationMap::plan,py::arg("start"),py::arg("goal"),py::arg("now"),py::arg("radius")=.27,py::arg("max_step")=.22)
      .def("flat_corridor",&NavigationMap::flat_corridor,py::arg("origin"),py::arg("heading"),py::arg("now"),py::arg("support_height"),py::arg("half_width"),py::arg("near_distance")=.3,py::arg("far_distance")=1.6,py::arg("maximum_age")=.5)
      .def("foothold",&NavigationMap::foothold,py::arg("desired"),py::arg("now"),py::arg("radius")=.12,py::arg("length")=.17,py::arg("width")=.085,py::arg("yaw")=0.,py::arg("xy_halfspaces")=Eigen::MatrixXd(0,3),py::arg("height_tolerance")=1e20,py::arg("maximum_age")=2.)
      .def("export_cells",&NavigationMap::export_cells).def("frontier",&NavigationMap::frontier,
          py::arg("start"),py::arg("now"),py::arg("heading"),py::arg("radius")=.27);
    auto detector=[](const py::array& rgb,const py::array& depth,const Eigen::Matrix3d& K,const Eigen::Matrix4d& T,int color){
        auto r=rgb.request(),d=depth.request();
        if(!rgb.dtype().is(py::dtype::of<unsigned char>())||!depth.dtype().is(py::dtype::of<float>())
          ||r.ndim!=3||r.shape[2]!=3||d.ndim!=2||r.shape[0]!=d.shape[0]||r.shape[1]!=d.shape[1]
          ||r.strides[0]<3*r.shape[1]||d.strides[0]<4*d.shape[1]||r.strides[1]!=3||r.strides[2]!=1||d.strides[1]!=4||!K.allFinite()||K(0,0)<=0||K(1,1)<=0||!T.allFinite())
            throw std::invalid_argument("RGB-D semantic input contract");
        return detect_color_object(static_cast<const unsigned char*>(r.ptr),r.strides[0],static_cast<const float*>(d.ptr),
          d.strides[0],r.shape[1],r.shape[0],K,T,color);
    };
    m.def("detect_color_object",detector);
    m.def("detect_red_object",[detector](const py::array& r,const py::array& d,const Eigen::Matrix3d& K,const Eigen::Matrix4d& T){return detector(r,d,K,T,0);});
}
