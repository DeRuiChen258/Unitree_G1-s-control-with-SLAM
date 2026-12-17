#include "visual/terrain_edges.hpp"
#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <numeric>
#include <random>
#include <stdexcept>
#include <vector>

namespace visual {
namespace {
struct PixelEdge {Eigen::Vector3d p;double lower,width;};
double quantile(std::vector<double> x,double f){
    std::sort(x.begin(),x.end());return x[std::min(x.size()-1,std::size_t(f*(x.size()-1)))];
}
}

DepthPitchCorrection correct_stair_pitch(const Eigen::Matrix<float,Eigen::Dynamic,3,Eigen::RowMajor>& p,
 int width,int height,const Eigen::Matrix4d& T){
    if(width<5||height<5||width>2048||height>2048||p.rows()!=int64_t(width)*height||!T.allFinite()
       ||(T.topLeftCorner<3,3>().transpose()*T.topLeftCorner<3,3>()-Eigen::Matrix3d::Identity()).norm()>1e-4)
        throw std::invalid_argument("stair pitch camera/cloud schema");
    DepthPitchCorrection out;out.points=p;out.transform=T;
    Eigen::Vector3d axis(T(0,0),T(1,0),0.);
    if(axis.norm()<1e-6)return out;
    axis.normalize();std::vector<Eigen::Vector3d> normals;
    for(int y=2;y<height-2;y+=3)for(int x=2;x<width-2;x+=3){
        Eigen::Vector3d c=p.row(y*width+x).cast<double>().transpose();
        Eigen::Vector3d left=p.row(y*width+x-2).cast<double>().transpose(),right=p.row(y*width+x+2).cast<double>().transpose();
        Eigen::Vector3d up=p.row((y-2)*width+x).cast<double>().transpose(),down=p.row((y+2)*width+x).cast<double>().transpose();
        if(!c.allFinite()||!left.allFinite()||!right.allFinite()||!up.allFinite()||!down.allFinite())continue;
        if(std::max({std::abs(left.z()-c.z()),std::abs(right.z()-c.z()),std::abs(up.z()-c.z()),std::abs(down.z()-c.z())})>.025)continue;
        Eigen::Vector3d horizontal=right-left,vertical=down-up,normal=horizontal.cross(vertical);
        if(normal.norm()<1e-8||horizontal.norm()>.25||vertical.norm()>.25)continue;
        normal.normalize();if(normal.z()<0.)normal=-normal;
        if(normal.z()<std::cos(.14))continue;
        normals.push_back(normal);
    }
    out.support_pixels=int(normals.size());
    if(normals.size()<100)return out;
    std::vector<double> xs,ys,zs;
    for(const auto& normal:normals){xs.push_back(normal.x());ys.push_back(normal.y());zs.push_back(normal.z());}
    out.measured_normal=Eigen::Vector3d(quantile(xs,.5),quantile(ys,.5),quantile(zs,.5)).normalized();
    std::vector<double> residuals;
    for(const auto& normal:normals)residuals.push_back(std::acos(std::clamp(normal.dot(out.measured_normal),-1.,1.)));
    out.dispersion_rad=quantile(residuals,.9);
    const double angle=std::atan2(axis.dot(out.measured_normal.cross(Eigen::Vector3d::UnitZ())),out.measured_normal.z());
    if(out.dispersion_rad>.01||std::abs(angle)>.08)return out;
    out.valid=true;out.delta_rad=angle;
    Eigen::Matrix3d correction=Eigen::AngleAxisd(angle,axis).toRotationMatrix();
    const Eigen::Vector3d origin=T.topRightCorner<3,1>();
    for(Eigen::Index i=0;i<p.rows();++i){
        if(!p.row(i).allFinite())continue;
        out.points.row(i)=(correction*(p.row(i).cast<double>().transpose()-origin)+origin).cast<float>().transpose();
    }
    out.transform.topLeftCorner<3,3>()=correction*T.topLeftCorner<3,3>();
    return out;
}

Eigen::MatrixXd depth_edges(const Eigen::Matrix<float,Eigen::Dynamic,3,Eigen::RowMajor>& p,
 int width,int height,const Eigen::Vector2d& viewing_forward){
    if(width<3||height<3||width>2048||height>2048||p.rows()!=int64_t(width)*height
       ||!viewing_forward.allFinite()||viewing_forward.norm()<1e-6)
        throw std::invalid_argument("organized depth edge schema");
    std::vector<PixelEdge> candidates;
    for(int y=0;y<height-1;++y)for(int x=0;x<width;++x){
        const auto a=p.row(y*width+x),b=p.row((y+1)*width+x);
        if(!a.allFinite()||!b.allFinite()||std::abs(a.z()-b.z())<=.06)continue;
        bool first=a.z()>b.z();int inside=first?y-1:y+2;
        if(inside<0||inside>=height)continue;
        Eigen::Vector3d upper=(first?a:b).cast<double>().transpose(),inner=p.row(inside*width+x).cast<double>().transpose();
        if(!inner.allFinite()||std::abs(upper.z()-inner.z())>=.003)continue;
        const double pixel=(upper-inner).head<2>().norm();
        if(pixel<=1e-6||pixel>=.04)continue;
        // The upper plane terminates between these adjacent image rays.
        // Extrapolate half a pixel on that SAME plane, never towards the
        // first lower-plane pixel behind the occlusion.
        candidates.push_back({upper+.5*(upper-inner),double(first?b.z():a.z()),pixel});
    }
    std::sort(candidates.begin(),candidates.end(),[](const auto& a,const auto& b){return a.p.z()<b.p.z();});
    std::vector<Eigen::Matrix<double,1,9>> lines;std::mt19937 random(0);
    const Eigen::Vector2d lateral(-viewing_forward.y(),viewing_forward.x());
    for(std::size_t begin=0;begin<candidates.size()&&lines.size()<64;){
        std::size_t end=begin+1;
        while(end<candidates.size()&&candidates[end].p.z()-candidates[begin].p.z()<.015)++end;
        std::vector<std::size_t> remaining(end-begin);std::iota(remaining.begin(),remaining.end(),begin);
        for(int cluster=0;cluster<32&&remaining.size()>=8&&lines.size()<64;++cluster){
            std::vector<std::size_t> best;
            for(int trial=0;trial<64;++trial){
                auto ia=remaining[random()%remaining.size()],ib=remaining[random()%remaining.size()];
                Eigen::Vector2d a=candidates[ia].p.head<2>(),axis=candidates[ib].p.head<2>()-a;
                if(axis.norm()<.12)continue;
                axis.normalize();Eigen::Vector2d normal(-axis.y(),axis.x());std::vector<std::size_t> inliers;
                for(auto i:remaining)
                    if(std::abs(normal.dot(candidates[i].p.head<2>()-a))<=std::max(.003,.5*candidates[i].width+.001))inliers.push_back(i);
                if(inliers.size()>best.size())best=std::move(inliers);
            }
            if(best.size()<8)break;
            Eigen::Vector2d center=Eigen::Vector2d::Zero();
            for(auto i:best)center+=candidates[i].p.head<2>();
            center/=best.size();
            Eigen::Matrix2d covariance=Eigen::Matrix2d::Zero();
            for(auto i:best){Eigen::Vector2d delta=candidates[i].p.head<2>()-center;covariance+=delta*delta.transpose();}
            Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> solver(covariance);
            if(solver.info()!=Eigen::Success)break;
            Eigen::Vector2d axis=solver.eigenvectors().col(1);if(axis.dot(lateral)<0)axis=-axis;
            Eigen::Vector2d normal(-axis.y(),axis.x());
            std::vector<double> positions,residuals,widths,heights,lower;
            for(auto i:best){const auto& c=candidates[i];positions.push_back(axis.dot(c.p.head<2>()-center));
                residuals.push_back(std::abs(normal.dot(c.p.head<2>()-center)));widths.push_back(c.width);heights.push_back(c.p.z());lower.push_back(c.lower);}
            double lo=quantile(positions,.02),hi=quantile(positions,.98);
            if(hi-lo>=.12){
                Eigen::Vector2d a=center+lo*axis,b=center+hi*axis;double z=quantile(heights,.5);
                Eigen::Matrix<double,1,9> row;
                row<<a.x(),a.y(),z,b.x(),b.y(),z,quantile(lower,.5),
                    std::max(.001,2*quantile(residuals,.95)+quantile(widths,.5)),double(best.size());
                lines.push_back(row);
            }
            std::sort(best.begin(),best.end());
            remaining.erase(std::remove_if(remaining.begin(),remaining.end(),[&](auto i){return std::binary_search(best.begin(),best.end(),i);}),remaining.end());
        }
        begin=end;
    }
    Eigen::MatrixXd output(lines.size(),9);
    for(std::size_t i=0;i<lines.size();++i)output.row(i)=lines[i];
    return output;
}
}
