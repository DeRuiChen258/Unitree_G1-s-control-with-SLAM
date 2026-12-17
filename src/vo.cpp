#include "visual/vo.hpp"
#include <opencv2/imgproc.hpp>
#include <opencv2/calib3d.hpp>
#include <cmath>
#include <stdexcept>
namespace visual {
RgbdVo::RgbdVo(double fx,double fy,double cx,double cy):K_(fx,0,cx,0,fy,cy,0,0,1),orb_(cv::ORB::create(1800)){
    if(!std::isfinite(fx)||!std::isfinite(fy)||!std::isfinite(cx)||!std::isfinite(cy)||fx<=0||fy<=0)
        throw std::invalid_argument("VO calibration");
}
void RgbdVo::reset(){
    descriptors_.release();depth_.release();keypoints_.clear();pose_=cv::Matx44d::eye();
    last_time_=-1;initialized_=lost_=false;
}
VoResult RgbdVo::track(const cv::Mat& rgb,const cv::Mat& depth,double ts){
    if(rgb.type()!=CV_8UC3||depth.type()!=CV_32FC1||rgb.size()!=depth.size()||rgb.empty()
       ||!std::isfinite(ts)||ts<0||ts<=last_time_)throw std::invalid_argument("VO RGB/depth/timestamp");
    VoResult out;out.timestamp=ts;out.T_odom_camera=pose_;
    last_time_=ts;
    if(lost_){out.status="LOST";return out;}
    cv::Mat gray,desc;std::vector<cv::KeyPoint> keys;
    cv::cvtColor(rgb,gray,cv::COLOR_RGB2GRAY);
    orb_->detectAndCompute(gray,cv::noArray(),keys,desc);
    out.features=int(keys.size());
    if(desc.rows<20){lost_=true;out.status="LOST";return out;}
    if(!initialized_){
        descriptors_=desc;keypoints_=keys;depth_=depth.clone();initialized_=true;
        out.status="INITIALIZED";return out; // Gauge origin, not a measured displacement.
    }
    std::vector<std::vector<cv::DMatch>> matches;
    cv::BFMatcher(cv::NORM_HAMMING).knnMatch(descriptors_,desc,matches,2);
    std::vector<cv::Point3f> object;std::vector<cv::Point2f> image;
    for(const auto& pair:matches){
        if(pair.size()!=2||pair[0].distance>=.75f*pair[1].distance)continue;
        auto a=keypoints_[pair[0].queryIdx].pt,b=keys[pair[0].trainIdx].pt;
        int x=cvRound(a.x),y=cvRound(a.y);
        if(x<0||y<0||x>=depth_.cols||y>=depth_.rows)continue;
        float z=depth_.at<float>(y,x);
        if(!std::isfinite(z)||z<.1||z>15)continue;
        object.emplace_back(float((a.x-K_(0,2))*z/K_(0,0)),float((a.y-K_(1,2))*z/K_(1,1)),z);
        image.push_back(b);
    }
    out.matches=int(object.size());
    cv::Mat r,t,inliers;
    bool solved=object.size()>=12&&cv::solvePnPRansac(object,image,K_,cv::noArray(),r,t,false,150,2.,.999,inliers);
    out.inliers=inliers.rows;
    if(!solved||inliers.rows<12||double(inliers.rows)/object.size()<.4){
        lost_=true;out.status="LOST";return out;
    }
    cv::Mat rotation;cv::Rodrigues(r,rotation);
    cv::Matx44d current_previous=cv::Matx44d::eye();
    for(int i=0;i<3;++i){
        current_previous(i,3)=t.at<double>(i);
        for(int j=0;j<3;++j)current_previous(i,j)=rotation.at<double>(i,j);
    }
    if(!cv::checkRange(cv::Mat(current_previous))){lost_=true;out.status="LOST";return out;}
    pose_=pose_*current_previous.inv(cv::DECOMP_SVD);
    descriptors_=desc;keypoints_=keys;depth_=depth.clone();
    out.T_odom_camera=pose_;out.valid=true;out.status="TRACKING";return out;
}
}
