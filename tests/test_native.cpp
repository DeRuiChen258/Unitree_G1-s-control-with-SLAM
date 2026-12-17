#include "visual/abi.h"
#include "visual/perception.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
#define CHECK(x) do {if(!(x))throw std::runtime_error(#x);}while(0)
int main(){
    vg_gate gate;vg_init(&gate);CHECK(vg_watchdog(&gate,0)==VG_LATCHED);
    double v[2]={.2,-.1},lo[2]={-1,-1},hi[2]={1,1};
    uint64_t epoch=vg_arm(&gate,7,0);CHECK(epoch==1);
    vg_command cmd{VISUAL_ABI_VERSION,7,epoch,1,0,.01,v,2};
    CHECK(vg_check(&gate,&cmd,0,lo,hi,2)==VG_OK);
    CHECK(vg_watchdog(&gate,.02)==VG_EXPIRED);
    cmd.sequence=2;cmd.timestamp=.02;cmd.expires=.03;
    CHECK(vg_check(&gate,&cmd,.02,lo,hi,2)==VG_LATCHED);
    cmd.epoch=vg_arm(&gate,7,.02);cmd.sequence=1;
    CHECK(vg_check(&gate,&cmd,.02,lo,hi,2)==VG_OK);
    CHECK(vg_check(&gate,&cmd,.02,lo,hi,2)==VG_INVALID); // Replay latches stop.
    cmd.epoch=vg_arm(&gate,7,.02);cmd.owner=8;
    CHECK(vg_check(&gate,&cmd,.02,lo,hi,2)==VG_OWNER);
    cmd.epoch=vg_arm(&gate,7,.02);cmd.owner=7;v[0]=NAN;
    CHECK(vg_check(&gate,&cmd,.02,lo,hi,2)==VG_INVALID);
    cmd.epoch=vg_arm(&gate,7,.02);v[0]=2;
    CHECK(vg_check(&gate,&cmd,.02,lo,hi,2)==VG_INVALID);
    cmd.epoch=vg_arm(&gate,7,.02);v[0]=0;cmd.timestamp=.04;
    CHECK(vg_check(&gate,&cmd,.02,lo,hi,2)==VG_INVALID);
    using namespace visual;
    Camera c{1,1,0,0,.1,10,false};Grid g{-2,-2,1,5,5};
    std::array<float,16> t={1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1};
    float depth[]={1,2,99,0,NAN,99}; // Two rows, one padding element per row.
    auto p=project(depth,2,2,12,c,t,false);
    CHECK(p.size()==4&&p[0].z==1&&p[1].x==2&&std::isnan(p[2].z)&&std::isnan(p[3].z));
    c.radial=true;p=project(depth,2,2,12,c,t,false);
    CHECK(std::abs(p[1].z-std::sqrt(2.f))<1e-5);
    auto vxl=voxel_filter({{-.1f,0,0},{-.2f,0,0},{.1f,0,0},{NAN,0,0}},1);
    CHECK(vxl.size()==2&&std::abs(vxl[0].x+.15f)<1e-6);
    auto map=terrain({},g,.04,.3);
    for(std::size_t i=0;i<map.count.size();++i)CHECK(map.count[i]==0&&!map.traversable[i]&&std::isnan(map.mean[i]));
    bool rejected=false;t[0]=-1;
    try{validate(c,g,t);}catch(const std::invalid_argument&){rejected=true;}CHECK(rejected);
    std::cout<<"PASS: C ABI, ownership, epoch, replay, TTL, watchdog latch, NaN/limits, stride, radial depth, negative voxels, unknown map, SE3\n";
}
