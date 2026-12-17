#pragma once
#include <algorithm>
#include <cmath>
#include <iostream>
#include <vector>
#include <cstdint>
namespace audit {
inline int mode=0; // 0 reference, 1 unified, 2 stationary ramp
inline bool enabled=false,stationary=false;
struct Round {
    int calls=0,l1=0,l2=0,step=0,fold=0,curv=0,dk=0,degenerate=0,early=0;
    int terminal=0,start=0,travel=0,near05=0,near1=0,slope=0,other=0,pass=0;
    int candidates=0,join=0,center=0,lateral=0,profile=0,accepted=0;
    bool shifted=false;
    void print() const {
        for(int x:{calls,l1,l2,step,fold,curv,dk,degenerate,early,terminal,start,travel,near05,near1,
                   slope,other,pass,candidates,join,center,lateral,profile,accepted})std::cout<<' '<<x;
    }
};
inline Round rounds[3];
inline Round *r=&rounds[0];
inline void begin(int m,bool at_rest) {
    mode=m;stationary=at_rest;enabled=true;
    for(auto &v:rounds)v={};
    r=&rounds[0];
}
inline double budget(double s,double configured) {
    if(mode==2 && stationary) return std::min(configured,.03+.15*std::clamp(s,0.,1.));
    return configured;
}
// Exact disk against occupied cell boxes at every position, independent
// of the front index. No lateral shift gets the front pad a second time.
template<class Index>
bool hit(const std::vector<int8_t>& grid,const Index& index,int rows,int cols,double ox,double oy,
         double res,double rear,double front,double radius,double extra,
         double x,double y,double yaw,double station,bool shifted) {
    if(!std::isfinite(x+y+yaw+station) || !(res>0) || grid.size()!=size_t(rows*cols))return true;
    double c=std::cos(yaw),s=std::sin(yaw);
    for(double offset:{-rear,0.,front}){
        double cx=x+offset*c,cy=y+offset*s;
        if(cx-radius<ox || cy-radius<oy || cx+radius>=ox+cols*res || cy+radius>=oy+rows*res)return true;
        if(!shifted && index.intersectsCircle(cx,cy,radius+budget(station,extra)))return true;
        int x0=std::max(0,int(std::floor((cx-radius-ox)/res))-1);
        int y0=std::max(0,int(std::floor((cy-radius-oy)/res))-1);
        int x1=std::min(cols-1,int(std::floor((cx+radius-ox)/res)));
        int y1=std::min(rows-1,int(std::floor((cy+radius-oy)/res)));
        for(int i=y0;i<=y1;++i)for(int j=x0;j<=x1;++j){
            if(grid[i*cols+j]<99)continue;
            double dx=std::max(std::abs(cx-ox-(j+.5)*res)-res*.5,0.);
            double dy=std::max(std::abs(cy-oy-(i+.5)*res)-res*.5,0.);
            if(dx*dx+dy*dy<=radius*radius)return true;
        }
    }
    return false;
}
}
#define P1_CHECK(X,Y,H,S,SHIFT) ((audit::enabled && audit::mode!=0) ? audit::hit(terrain_grid_,front_occupied_index_,map_rows,map_cols,map_o_x,map_o_y,map_res,rear_collision_circle_spacing,collision_circle_spacing,OBS_DIS,front_obstacle_tracking_margin_m_,X,Y,H,S,SHIFT) : FootprintBlocked(X,Y,H))
