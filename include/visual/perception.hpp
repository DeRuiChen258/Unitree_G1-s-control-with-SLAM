#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>
namespace visual {
struct Camera { float fx,fy,cx,cy,min_depth,max_depth; bool radial; };
struct Grid { float x0,y0,resolution; int width,height; };
struct Point { float x,y,z; };
struct Terrain { std::vector<float> minimum,maximum,mean,roughness,slope;
                 std::vector<uint32_t> count; std::vector<uint8_t> traversable; };
void validate(const Camera&, const Grid&, const std::array<float,16>&);
std::vector<Point> project(const float*,int,int,std::size_t,const Camera&,
                           const std::array<float,16>&,bool median);
std::vector<Point> voxel_filter(const std::vector<Point>&,float);
Terrain terrain(const std::vector<Point>&,const Grid&,float max_roughness,float max_slope);
#ifdef VISUAL_WITH_CUDA
class GpuPipeline {
    struct Impl;
    Impl *impl_;
public:
    GpuPipeline(int width,int height,Grid grid);
    ~GpuPipeline();
    GpuPipeline(const GpuPipeline&)=delete;
    std::pair<std::vector<Point>,Terrain> run(const float*,std::size_t,const Camera&,
        const std::array<float,16>&,bool,float,float);
    float kernel_ms() const;
};
/* Bounded 3-D voxel aggregation. Unknown cells are NaN, not free space.
   Input outside the declared ROI is discarded explicitly. Reusable device storage. */
class GpuVoxels {
    struct Impl; Impl *impl_;
public:
    GpuVoxels(int capacity,std::array<float,3> origin,float size,std::array<int,3> dimensions);
    ~GpuVoxels();
    GpuVoxels(const GpuVoxels&)=delete;
    std::pair<std::vector<Point>,std::vector<uint32_t>> run(const std::vector<Point>&);
};
#endif
}
