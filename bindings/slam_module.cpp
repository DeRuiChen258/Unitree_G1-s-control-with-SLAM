#include <System.h>
#include <MapPoint.h>
#include <LocalMapping.h>
#include <LoopClosing.h>
#include <Atlas.h>
#include <fstream>
#include <pybind11/pybind11.h>
#include <pybind11/numpy.h>
#include <pybind11/eigen.h>
#include <memory>
#include <cmath>
namespace py=pybind11;
class OrbSlam {
    std::unique_ptr<ORB_SLAM3::System> system_;
    bool closed_=false;double timestamp_=-1;
    void stop(){
        if(closed_)return;
        // This audited upstream build does not join its worker threads in
        // Shutdown. Join before its atlas serialization and trajectory export.
        system_->mpLocalMapper->RequestFinish();system_->mpLoopCloser->RequestFinish();
        if(system_->mptLocalMapping->joinable())system_->mptLocalMapping->join();
        if(system_->mptLoopClosing->joinable())system_->mptLoopClosing->join();
        system_->Shutdown();closed_=true;
    }
public:
    OrbSlam(const std::string& vocabulary,const std::string& settings){
        system_.reset(new ORB_SLAM3::System(vocabulary,settings,ORB_SLAM3::System::RGBD,false));
    }
    ~OrbSlam(){stop();}
    py::dict track(const py::array& rgb,const py::array& depth,double timestamp){
        auto r=rgb.request(),d=depth.request();
        if(closed_||!std::isfinite(timestamp)||timestamp<=timestamp_||timestamp<0
          ||!rgb.dtype().is(py::dtype::of<uint8_t>())||!depth.dtype().is(py::dtype::of<float>())
          ||r.ndim!=3||r.shape[2]!=3||d.ndim!=2||r.shape[0]!=d.shape[0]||r.shape[1]!=d.shape[1]
          ||r.strides[2]!=1||r.strides[1]!=3||r.strides[0]<3*r.shape[1]
          ||d.strides[1]!=4||d.strides[0]<4*d.shape[1])
            throw std::invalid_argument("SLAM expects monotonic timestamp and explicit RGB uint8/depth float32 meters");
        timestamp_=timestamp;
        cv::Mat image(r.shape[0],r.shape[1],CV_8UC3,r.ptr,r.strides[0]),dep(d.shape[0],d.shape[1],CV_32FC1,d.ptr,d.strides[0]);
        Sophus::SE3f pose;
        {py::gil_scoped_release release;pose=system_->TrackRGBD(image,dep,timestamp);}
        int state=system_->GetTrackingState();auto points=system_->GetTrackedMapPoints();auto keys=system_->GetTrackedKeyPointsUn();
        py::dict out;out["tracking_state"]=state;out["valid"]=(state==2);
        out["timestamp"]=timestamp;out["features"]=keys.size();out["map_changed"]=system_->MapChanged();
        Eigen::Matrix4f Twc=pose.inverse().matrix();out["T_map_camera"]=Twc;
        std::vector<Eigen::Vector3f> cloud;long map_id=-1,big_change=-1;
        for(auto p:points)if(p&&!p->isBad()){
            cloud.push_back(p->GetWorldPos());
            if(p->GetMap()){map_id=static_cast<long>(p->GetMap()->GetId());big_change=p->GetMap()->GetLastBigChangeIdx();}
        }
        out["map_id"]=map_id;out["big_change_index"]=big_change;out["tracked_map_points"]=cloud.size();
        py::array_t<float> array({py::ssize_t(cloud.size()),py::ssize_t(3)});
        for(std::size_t i=0;i<cloud.size();++i)for(int j=0;j<3;++j)array.mutable_at(i,j)=cloud[i][j];
        out["map_points"]=array;return out;
    }
    py::dict save(const std::string& trajectory,const std::string& keyframes){
        if(!closed_){py::gil_scoped_release release;stop();}
        // Upstream dereferences vpKFs[0] even when the active map was reset
        // just before shutdown. Empty optimized output is legitimate then;
        // the independently streamed online poses remain available.
        auto count=system_->mpAtlas->GetAllKeyFrames().size();
        if(count)system_->SaveTrajectoryTUM(trajectory);
        else {std::ofstream empty(trajectory);}
        system_->SaveKeyFrameTrajectoryTUM(keyframes);
        py::dict status;status["active_map_keyframes"]=count;
        status["optimized_trajectory_status"]=count?"EXPORTED":"EMPTY_ACTIVE_MAP_AFTER_RESET";
        return status;
    }
};
PYBIND11_MODULE(visual_slam,m){
    m.attr("backend")="Existing CPU ORB-SLAM3: real tracking/local mapping/loop closure/relocalization";
    py::class_<OrbSlam>(m,"OrbSlam").def(py::init<const std::string&,const std::string&>())
      .def("track",&OrbSlam::track).def("save",&OrbSlam::save);
}
