#pragma once
#include <Eigen/Core>

namespace visual {
struct DepthPitchCorrection {
    bool valid=false;
    double delta_rad=0.,dispersion_rad=0.;
    int support_pixels=0;
    Eigen::Vector3d measured_normal{0.,0.,1.};
    Eigen::Matrix4d transform=Eigen::Matrix4d::Identity();
    Eigen::Matrix<float,Eigen::Dynamic,3,Eigen::RowMajor> points;
};
// Source staircase geometry assumes horizontal tread planes. Correct only
// their measured pitch residual around the optical right axis, in odom.
DepthPitchCorrection correct_stair_pitch(
    const Eigen::Matrix<float,Eigen::Dynamic,3,Eigen::RowMajor>& organized_points,
    int width,int height,const Eigen::Matrix4d& T_odom_optical);

// Rows: observed endpoint A xyz, endpoint B xyz, lower visible height,
// full edge-position uncertainty, number of supporting image pixels.
Eigen::MatrixXd depth_edges(
    const Eigen::Matrix<float,Eigen::Dynamic,3,Eigen::RowMajor>& organized_points,
    int width,int height,const Eigen::Vector2d& viewing_forward);
}
