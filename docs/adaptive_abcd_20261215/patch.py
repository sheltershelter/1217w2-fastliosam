import sys
from pathlib import Path
p=Path(sys.argv[1])/'src/build_cost_map_core.cpp'
s=p.read_text()
start=s.index('  auto raw=',s.index('void BuildCostMap::ProcessLocalScan'))
end=s.index('\n}',start)
s='#include <fstream>\n#include <sys/resource.h>\n'+s[:start]+'''
  static std::ifstream plan(std::getenv("AB_GEOM"));
  static std::ofstream bench(std::getenv("AB_BENCH"));
  long long tag; int nx,ny,x0,y0;
  if(!(plan>>tag>>nx>>ny>>x0>>y0)||tag!=rclcpp::Time(msg.header.stamp).nanoseconds()||!exact_pose||!ground||!non_ground)
    throw std::runtime_error("unpaired scan");
  auto wall=std::chrono::steady_clock::now();
  auto cpu=std::clock();
  grid_map::Position ctr((x0+nx/2.)*local_map_res_,(y0+ny/2.)*local_map_res_);
  if(local_map_.getSize().x()!=nx||local_map_.getSize().y()!=ny)
    local_map_.setGeometry(grid_map::Length(nx*local_map_res_,ny*local_map_res_),local_map_res_,ctr);
  else local_map_.setPosition(ctr);
'''+s[start:end]+'''
  double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-wall).count();
  double cpu_ms=1000.*(std::clock()-cpu)/CLOCKS_PER_SEC;
  struct rusage ru;getrusage(RUSAGE_SELF,&ru);
  bench<<tag<<","<<ms<<","<<cpu_ms<<","<<ru.ru_maxrss<<std::endl;
'''+s[end:]
p.write_text(s)
