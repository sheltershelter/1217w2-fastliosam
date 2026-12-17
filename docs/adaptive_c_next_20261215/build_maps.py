"""Generate a sandbox-only W2 test executable, no ROS package installation."""
from pathlib import Path
import os
h=Path(os.environ['H']);p=h/'g/src/build_cost_map_core.cpp'
s=p.read_text()
def sub(a,b):
 global s
 assert s.count(a)==1,a
 s=s.replace(a,b)
sub('int8_t encodeTerrainCost', '''// Offline geometry supplied once per paired scan, in integer vehicle cells.
struct Window {
  int w=100,h=100,x=-50,y=-50;
  bool active=false;
  bool inside(int i,int j) const {
    return i>=x-1 && i<x+w+1 && j>=y-1 && j<y+h+1;
  }
};
thread_local Window win;
int8_t encodeTerrainCost''')
sub('    if (weak_point || (!std::isfinite(cost) && to_global)) {','''    // Geometric hard hits still enter the full-sized memory. Only skip
    // non-measured global-prior queries outside the padded publication ROI.
    if (win.active && !std::isfinite(cost) && !win.inside(49-x,49-y)) {
      traversability(x,y)=cost;
      continue;
    }
    if (weak_point || (!std::isfinite(cost) && to_global)) {''')
start=s.index('  auto raw=',s.index('void BuildCostMap::ProcessLocalScan'))
end=s.index('\n}',start)
s='#include <fstream>\n#include <sys/resource.h>\n'+s[:start]+'''
  static std::ifstream plan(std::getenv("AB_GEOM"));
  static std::ofstream bench(std::getenv("AB_BENCH"));
  long long tag; int mode;
  if(!(plan>>tag>>win.w>>win.h>>win.x>>win.y>>mode)||tag!=rclcpp::Time(msg.header.stamp).nanoseconds()||!exact_pose||!ground||!non_ground)
    throw std::runtime_error("unpaired scan");
  auto wall=std::chrono::steady_clock::now();
  auto cpu=std::clock();
  const double r=local_map_res_;
  if(mode==1){
    grid_map::Position ctr((win.x+win.w/2.)*r,(win.y+win.h/2.)*r);
    if(local_map_.getSize().x()!=win.w||local_map_.getSize().y()!=win.h)
      local_map_.setGeometry(grid_map::Length(win.w*r,win.h*r),r,ctr);
    else local_map_.setPosition(ctr);
  }
  win.active=mode==2;
'''+s[start:end]+'''
  double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-wall).count();
  double cpu_ms=1000.*(std::clock()-cpu)/CLOCKS_PER_SEC;
  struct rusage ru;getrusage(RUSAGE_SELF,&ru);
  bench<<tag<<","<<ms<<","<<cpu_ms<<","<<ru.ru_maxrss<<std::endl;
'''+s[end:]
sub('  publishGrid(local_map_, "traversability", local_inflation_radius_, stamp, false,', '''  // Never feed a clipped or extended grid back to the historical observer.
  if (mode==2 && win.x+win.w>50) {
    // Build the forward strip separately, keeping four cells at its inner
    // seam, and three beyond the requested edge (step=2, inflation=1).
    grid_map::GridMap base;
    std::swap(base,local_map_);
    const int xmax=win.x+win.w+3, xmin=44;
    local_map_=grid_map::GridMap(base.getLayers());
    local_map_.setFrameId("veh");
    local_map_.setGeometry({(xmax-xmin)*r,100*r},r,{(xmax+xmin)*.5*r,0});
    win.active=false;
    fillElevation(local_map_,cloud);fillLocalContinuousCost(to_global);
    grid_map::GridMap joint(base.getLayers());
    joint.setFrameId("veh");
    joint.setGeometry({(50+xmax)*r,100*r},r,{(xmax-50)*.5*r,0});
    for(const auto &name:base.getLayers()){
      joint[name].rightCols(100)=base[name];
      joint[name].leftCols(xmax-50)=local_map_[name].leftCols(xmax-50);
    }
    // The last two original cells can now see additional slope/step
    // support. Retain the more conservative observed cost at this seam.
    for(int ix=48;ix<50;++ix)for(int iy=0;iy<100;++iy){
      float &v=joint["traversability"](xmax-1-ix,iy);
      float z=local_map_["traversability"](xmax-1-ix,iy);
      if(std::isfinite(z)&&(z>=.99f || (std::isfinite(v)&&z>v)))v=z;
    }
    for(auto &i:front_obstacle_cells)i.x()+=xmax-50;
    win.active=true;
    publishGrid(joint,"traversability",local_inflation_radius_,stamp,false,nullptr,front_obstacle_cells);
    std::swap(base,local_map_);
  } else publishGrid(local_map_, "traversability", local_inflation_radius_, stamp, false,''')
sub('    pubLocalOccupancyGridMap_->publish(msg);','''    if(win.active && (win.w!=100 || win.h!=100)){
      // Crop AFTER terrain geometry, temporal review, inflation and front hits.
      int left=win.x+50,bottom=win.y+50, stride=msg.info.width;
      if(left<0 || bottom<0 || left+win.w>stride || bottom+win.h>int(msg.info.height) ||
         (map.getStartIndex()!=0).any()) throw std::runtime_error("crop bounds");
      std::vector<int8_t> cropped(win.w*win.h);
      for(int row=0;row<win.h;row++)
        std::copy_n(msg.data.begin()+(row+bottom)*stride+left,win.w,cropped.begin()+row*win.w);
      msg.data.swap(cropped);
      msg.info.width=win.w;msg.info.height=win.h;
      msg.info.origin.position.x=win.x*local_map_res_;
      msg.info.origin.position.y=win.y*local_map_res_;
      pubLocalOccupancyGridMap_->publish(msg);
      if(pub_local_layers_->get_subscription_count()>0){
        grid_map::GridMap view(map.getLayers());
        view.setFrameId("veh");
        view.setGeometry({win.w*local_map_res_,win.h*local_map_res_},local_map_res_,
                       {(win.x+win.w*.5)*local_map_res_,(win.y+win.h*.5)*local_map_res_});
        view.setTimestamp(stamp.nanoseconds());
        for(const auto &name:map.getLayers())
          view[name]=map[name].block(stride-left-win.w,100-bottom-win.h,win.w,win.h);
        pub_local_layers_->publish(grid_map::GridMapRosConverter::toMessage(view));
      }
      return;
    }
    pubLocalOccupancyGridMap_->publish(msg);''')
p.write_text(s)
