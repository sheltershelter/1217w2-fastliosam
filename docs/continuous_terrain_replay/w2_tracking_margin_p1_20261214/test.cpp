#include "probe.hpp"
#include "lattice_planner/scout_hardware.hpp"
#include "lattice_planner/frenet_lattice.hpp"
#include <stdexcept>
using namespace frenet_lattice;
int main(){
  const auto check=[](bool ok,const char* msg) {
    if(!ok)throw std::runtime_error(msg);
    std::cout<<"PASS "<<msg<<"\n";
  };
  scout_hardware::FrontOccupiedIndex index;
  index.reset(100,100,-15,-15,.3);
  std::vector<int8_t> data(10000,0);
  auto hit=[&](double x,double y,double station,bool shifted) {
    return audit::hit(data,index,100,100,-15,-15,.30,.12,.325,.30,.18,x,y,0.,station,shifted);
  };
  audit::begin(1,true);
  data[51*100+49]=100;
  check(hit(0,.03,0,true),"side box hit outside front index");
  check(!hit(0,-.02,0,true),"side box separation");
  data[51*100+49]=-1;
  check(!hit(0,.03,0,true),"unknown remains a terrain input");
  data[51*100+49]=0;
  data[51*100+52]=99;
  index.addCell(51,52,.6,.3);
  check(hit(0,0,0,false),"fixed front buffer at rest");
  check(!hit(0,.03,0,true),"offset pose does not double count");
  audit::begin(2,true);
  check(!hit(0,0,0,false) && hit(0,0,1,false),"ramp grows over 1 m");
  audit::begin(2,false);
  check(hit(0,0,0,false),"moving uses full pad");
  check(hit(-15.,0,0,true),"out of bounds blocked");
  ReferenceLine ref;
  check(ref.Build({{0,0},{2,0},{4,0}}),"straight reference");
  PlanConfig cfg; cfg.sample_ds_m=.05;cfg.max_curvature=2.;cfg.max_dkappa_ds=8;
  double max_legal=0;
  for(double l:cfg.lateral_offsets){
    if(l<0)continue;
    std::vector<CartesianPoint> v;
    double energy;
    const bool legal=SampleQuinticSegment(ref,{0,0,0,0},{2.5,l,0,0},cfg,v,energy);
    if(legal)max_legal=l;
    auto relaxed=cfg;
    relaxed.max_dkappa_ds=100;relaxed.max_curvature=100;
    if(!SampleQuinticSegment(ref,{0,0,0,0},{2.5,l,0,0},relaxed,v,energy))throw std::runtime_error("poly failed");
    double dk=0;
    for(size_t i=1;i<v.size();i++)dk=std::max(dk,std::abs(v[i].kappa-v[i-1].kappa)/std::hypot(v[i].x-v[i-1].x,v[i].y-v[i-1].y));
    std::cout<<"l="<<l<<" l_at_0.5="<<v[10].l<<" peak_discrete_dk="<<dk<<" legal="<<legal<<"\n";
  }
  check(max_legal==2.2,"maximum legal sampled offset");
}
