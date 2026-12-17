#pragma once
#include "probe.hpp"
#include "lattice_planner/scout_hardware.hpp"
#include <stdexcept>
namespace dual {
struct Layer {
    bool active=false,early_sweep=false;
    double target=0.,ox=-15,oy=-15,res=.30,tx=0.,ty=0.,c=1.,s=0.;
    std::vector<int8_t> local,native;
    scout_hardware::FrontOccupiedIndex front;
    void init(const std::vector<int8_t> &raw, const std::vector<int8_t> &unrotated,
              double map_x,double map_y,double cell,double x,double y,double angle) {
        if(raw.size()!=10000 || unrotated.size()!=10000 || !(cell>0))throw std::runtime_error("invalid layer");
        local=raw;native=unrotated;ox=map_x;oy=map_y;res=cell;
        tx=x;ty=y;c=std::cos(angle);s=std::sin(angle);
        front.reset(100,100,ox,oy,res);
        for(int i=0;i<100;i++)for(int j=0;j<100;j++){
            const double a=ox+j*res,b=oy+i*res;
            if(local[i*100+j]>=99 && a+res>.325f && a<4.5 && b<1.5 && b+res> -1.5)
                front.addCell(i,j,a,b);
        }
    }
    void select(int mode,bool available) {
        active=mode>0 && available;
        early_sweep=active && mode==5;
        constexpr double targets[]={0.,0.,.10,.15,.20,.15};
        target=targets[mode];
    }
    // Query the original unrotated squares. No nearest-pixel distance approximation.
    double gap(double x,double y,double radius,double cap) const {
        const double u=tx+c*x-s*y-ox, v=ty+s*x+c*y-oy, span=radius+cap;
        double best=std::min({span,u,v,100*res-u,100*res-v});
        if(best<=0)return -radius;
        double sq=best*best;
        const int x0=std::max(0,int(std::floor((u-span)/res))-1);
        const int y0=std::max(0,int(std::floor((v-span)/res))-1);
        const int x1=std::min(99,int(std::floor((u+span)/res)));
        const int y1=std::min(99,int(std::floor((v+span)/res)));
        for(int i=y0;i<=y1;++i)for(int j=x0;j<=x1;++j){
            if(native[i*100+j]<99)continue;
            double dx=std::max(std::abs(u-(j+.5)*res)-res*.5,0.);
            double dy=std::max(std::abs(v-(i+.5)*res)-res*.5,0.);
            sq=std::min(sq,dx*dx+dy*dy);
        }
        return std::sqrt(sq)-radius;
    }
    bool hit(double rear,double forward,double radius,double extra,double x,double y,double yaw,
             double station,bool shifted) const {
        if(audit::hit(local,front,100,100,ox,oy,res,rear,forward,radius,extra,
                      x,y,yaw,station,shifted))return true;
        // 70 mm bounds the maximum nominal corner deficit (68.90 mm).
        // Compare the geometric minimum separately. Do not add it to the front tracking pad.
        const double limit=.070+(shifted?0.:target);
        for(double offset:{-rear,0.,forward}){
            if(gap(x+offset*std::cos(yaw),y+offset*std::sin(yaw),radius,limit+.001)<limit)return true;
        }
        return false;
    }
};
inline Layer plan;
}
#undef P1_CHECK
#define P1_CHECK(X,Y,H,S,SHIFT) (dual::plan.active ? dual::plan.hit(rear_collision_circle_spacing,collision_circle_spacing,OBS_DIS,front_obstacle_tracking_margin_m_,X,Y,H,S,SHIFT) : audit::hit(terrain_grid_,front_occupied_index_,map_rows,map_cols,map_o_x,map_o_y,map_res,rear_collision_circle_spacing,collision_circle_spacing,OBS_DIS,front_obstacle_tracking_margin_m_,X,Y,H,S,SHIFT))
