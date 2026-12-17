#pragma once
#include <opencv2/core.hpp>
#include <opencv2/features2d.hpp>
#include <string>
namespace visual {
struct VoResult {
    std::string status;
    int features=0,matches=0,inliers=0;
    double timestamp=0;
    bool valid=false;
    cv::Matx44d T_odom_camera=cv::Matx44d::eye();
};
/* RGB-D frame-to-frame ORB/PnP VO, not SLAM. LOST is latched until explicit reset.
   No world pose, scene ID, seed, reward or privileged geometry is accepted. */
class RgbdVo {
    cv::Matx33d K_;
    cv::Ptr<cv::ORB> orb_;
    cv::Mat descriptors_,depth_;
    std::vector<cv::KeyPoint> keypoints_;
    cv::Matx44d pose_=cv::Matx44d::eye();
    double last_time_=-1;
    bool initialized_=false,lost_=false;
public:
    explicit RgbdVo(double fx,double fy,double cx,double cy);
    VoResult track(const cv::Mat& rgb,const cv::Mat& depth,double timestamp);
    void reset();
};
}
