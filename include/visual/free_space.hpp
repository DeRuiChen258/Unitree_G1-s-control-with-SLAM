#pragma once
#include <Eigen/Core>
#include <array>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
namespace visual {
struct FreeSpaceCheck {
    bool free=false,occupied=false;int rays=0,camera_id=-1;
    double source_timestamp=-1;std::string reason="unobserved";
};
class DepthFreeSpace {
    struct Frame {
        Eigen::Matrix<float,Eigen::Dynamic,Eigen::Dynamic,Eigen::RowMajor> depth;
        Eigen::Matrix3d K,R,Kinv;Eigen::Vector3d origin;
        double timestamp=0,maximum_depth=0,zero_miss_ray_range=0;std::uint64_t sequence=0;
    };
    std::array<std::deque<std::shared_ptr<const Frame>>,3> frames_;
    mutable std::mutex mutex_;
    static FreeSpaceCheck evaluate(const Frame& frame,int camera,const Eigen::Vector3d& lower,const Eigen::Vector3d& upper,double clearance);
public:
    void observe(int camera_id,Eigen::Matrix<float,Eigen::Dynamic,Eigen::Dynamic,Eigen::RowMajor> depth,
        const Eigen::Matrix3d& K,const Eigen::Matrix4d& T,double timestamp,std::uint64_t sequence,double maximum_depth,double zero_miss_ray_range=0);
    FreeSpaceCheck box(const Eigen::Vector3d& lower,const Eigen::Vector3d& upper,double now,double maximum_age=.5,double clearance=.01)const;
};
}
