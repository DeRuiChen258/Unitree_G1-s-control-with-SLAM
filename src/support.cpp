#include "visual/control.hpp"
#include <algorithm>
#include <stdexcept>
namespace visual {
Mat support_polygon(const Eigen::Matrix<double,2,3>& feet,const std::vector<M3>& rotations,const Eigen::Vector2i& contacts){
    if(!feet.allFinite()||rotations.size()!=2)throw std::invalid_argument("support polygon input");
    std::vector<Eigen::Vector2d> points;
    for(int side=0;side<2;++side)if(contacts[side]){
        if(!rotations[side].allFinite())throw std::invalid_argument("support rotation");
        for(double x:{-.075,.075})for(double y:{-.023,.023}){
            V3 p=feet.row(side).transpose()+rotations[side]*V3(x,y,0);points.push_back(p.head<2>());
        }
    }
    if(points.empty())return Mat(0,3);
    std::sort(points.begin(),points.end(),[](const auto& a,const auto& b){return a.x()<b.x()||(a.x()==b.x()&&a.y()<b.y());});
    auto cross=[](const Eigen::Vector2d& a,const Eigen::Vector2d& b,const Eigen::Vector2d& c){
        return (b.x()-a.x())*(c.y()-a.y())-(b.y()-a.y())*(c.x()-a.x());
    };
    std::vector<Eigen::Vector2d> hull(2*points.size());int k=0;
    for(const auto& p:points){while(k>=2&&cross(hull[k-2],hull[k-1],p)<=0)--k;hull[k++]=p;}
    for(int i=int(points.size())-2,t=k+1;i>=0;--i){while(k>=t&&cross(hull[k-2],hull[k-1],points[i])<=0)--k;hull[k++]=points[i];}
    hull.resize(k-1);if(hull.size()<3)throw std::invalid_argument("degenerate physical support");
    Mat faces(hull.size(),3);
    for(std::size_t i=0;i<hull.size();++i){
        Eigen::Vector2d edge=hull[(i+1)%hull.size()]-hull[i],normal(edge.y(),-edge.x());normal.normalize();
        faces.row(i)<<normal.x(),normal.y(),normal.dot(hull[i])-.003;
    }return faces;
}
// Exact horizontal convex hull of actual material points. Point and line
// contacts remain degenerate supports, never an invented area.
Mat support_polygon_from_points(const Mat& material){
    if(material.cols()!=3||material.rows()<1||material.rows()>64||!material.allFinite()
       ||material.col(2).maxCoeff()-material.col(2).minCoeff()>.002)
        throw std::invalid_argument("horizontal material support points");
    std::vector<Eigen::Vector2d> points;
    for(int i=0;i<material.rows();++i)points.push_back(material.row(i).head<2>().transpose());
    std::sort(points.begin(),points.end(),[](const auto& a,const auto& b){return a.x()<b.x()||(a.x()==b.x()&&a.y()<b.y());});
    points.erase(std::unique(points.begin(),points.end(),[](const auto& a,const auto& b){return (a-b).squaredNorm()<1e-20;}),points.end());
    auto cross=[](const Eigen::Vector2d& a,const Eigen::Vector2d& b,const Eigen::Vector2d& c){return (b.x()-a.x())*(c.y()-a.y())-(b.y()-a.y())*(c.x()-a.x());};
    std::vector<Eigen::Vector2d> hull(2*points.size());int k=0;
    for(const auto& point:points){while(k>=2&&cross(hull[k-2],hull[k-1],point)<=0)--k;hull[k++]=point;}
    for(int i=int(points.size())-2,t=k+1;i>=0;--i){while(k>=t&&cross(hull[k-2],hull[k-1],points[i])<=0)--k;hull[k++]=points[i];}
    if(points.size()>1)hull.resize(k-1);else hull=points;
    if(hull.size()<3){
        Eigen::Vector2d along=Eigen::Vector2d::UnitX();
        if(hull.size()==2)along=(hull[1]-hull[0]).normalized();
        Eigen::Vector2d normal(-along.y(),along.x());Mat faces(4,3);
        double low=along.dot(points.front()),high=low,level=normal.dot(points.front());
        for(const auto& point:points){low=std::min(low,along.dot(point));high=std::max(high,along.dot(point));}
        faces.row(0)<<along.x(),along.y(),high;faces.row(1)<<-along.x(),-along.y(),-low;
        faces.row(2)<<normal.x(),normal.y(),level;faces.row(3)<<-normal.x(),-normal.y(),-level;return faces;
    }
    Mat faces(hull.size(),3);
    for(std::size_t i=0;i<hull.size();++i){Eigen::Vector2d edge=hull[(i+1)%hull.size()]-hull[i],normal(edge.y(),-edge.x());normal.normalize();faces.row(i)<<normal.x(),normal.y(),normal.dot(hull[i]);}
    return faces;
}

}
