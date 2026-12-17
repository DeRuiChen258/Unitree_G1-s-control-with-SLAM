#pragma once
#include <Eigen/Core>
#include <vector>
#include <array>
#include <string>
namespace visual {
struct TerrainSample {bool valid=false;double height=0,roughness=0,age=0;Eigen::Vector3d normal{0,0,1};};
struct NavigationPath {bool valid=false;std::vector<Eigen::Vector3d> points;int expanded=0;};
struct Foothold {bool valid=false;Eigen::Vector3d position{0,0,0};double roughness=0,support_fraction=0,cost=0;};
struct Detection {bool valid=false;Eigen::Vector3d position{0,0,0};Eigen::Vector3d extent{0,0,0};double confidence=0;std::array<int,4> box{0,0,0,0};};
struct CorridorCheck {bool valid=false;int checked_cells=0;std::string reason="unknown";Eigen::Vector3d blocked_point{0,0,0};};
class NavigationMap {
    struct Cell {float height=0,maximum=0,roughness=0;double timestamp=-1,contact_timestamp=-1;int count=0;bool contact_prior=false;};
    double x0_,y0_,resolution_;int width_,height_;
    std::vector<Cell> cells_;
    int index(double x,double y)const;
    bool traversable(int i,double now,double radius,double reference_height)const;
public:
    NavigationMap(double x0,double y0,double resolution,int width,int height);
    void update(const Eigen::Matrix<float,Eigen::Dynamic,3,Eigen::RowMajor>& points,double timestamp);
    void contact_support(const Eigen::Matrix<double,2,3>& feet,const Eigen::Vector2i& contacts,double timestamp);
    TerrainSample surface(double x,double y,double now)const;
    CorridorCheck flat_corridor(const Eigen::Vector3d& origin,const Eigen::Vector2d& heading,double now,double support_height,
        double half_width,double near_distance=.3,double far_distance=1.6,double maximum_age=.5)const;
    NavigationPath plan(const Eigen::Vector3d& start,const Eigen::Vector3d& goal,double now,double radius=.27,double max_step=.22)const;
    Foothold foothold(const Eigen::Vector3d& desired,double now,double radius=.12,double length=.17,double width=.085,double yaw=0.,
                     const Eigen::MatrixXd& xy_halfspaces=Eigen::MatrixXd(0,3),double height_tolerance=1e20,double maximum_age=2.)const;
    Eigen::MatrixXd export_cells(double now)const;
    Eigen::Vector3d frontier(const Eigen::Vector3d& start,double now,const Eigen::Vector3d& heading,double radius=.27)const;
};
Detection detect_red_object(const unsigned char* rgb,std::size_t rgb_stride,const float* depth,std::size_t depth_stride,
 int width,int height,const Eigen::Matrix3d& intrinsics,const Eigen::Matrix4d& transform);
Detection detect_color_object(const unsigned char* rgb,std::size_t rgb_stride,const float* depth,std::size_t depth_stride,
 int width,int height,const Eigen::Matrix3d& intrinsics,const Eigen::Matrix4d& transform,int color);
}
