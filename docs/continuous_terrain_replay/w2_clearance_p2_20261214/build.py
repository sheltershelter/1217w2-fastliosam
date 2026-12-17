"""Only compile temporary copies. Receive both maps without swapping the planner's protected map."""
from pathlib import Path
import sys,shlex,concurrent.futures,subprocess
cwd=Path(sys.argv[1]).resolve()
here=Path(__file__).resolve().parent
p1=here.parent/'w2_tracking_margin_p1_20261214'
def source(name):
    return (cwd/('p1_'+name+'.cpp')).read_text().replace('#include "probe.hpp"','#include "distance.hpp"')
def replace(s,key,value,n=1):
    assert s.count(key)==n,(key,s.count(key))
    return s.replace(key,value)
s=source('terrain')
s=replace(s,'const int cost = terrain_grid_[','const int cost = (dual::plan.active?dual::plan.local:terrain_grid_)[',2)
for term in ['double(image_dis.at<float>(row, col) * map_res - OBS_DIS)','double(image_dis.at<float>(row, col)) * map_res - OBS_DIS']:
    s=replace(s,term,'dual::plan.active?dual::plan.gap(cx,cy,OBS_DIS,terrain_clearance_margin_):'+term)
s=replace(s,'        if (P1_CHECK(x,y,yaw,along,false)) return collision();','''        if (P1_CHECK(x,y,yaw,along,false)) return collision();
        if(dual::plan.early_sweep && audit::r!=&audit::rounds[0]){
            const auto fail=[&](double x0,double y0,double h,double station){
                double margin=.03+.15*std::min(1.,station);
                for(double side:{-1.,-.5,.5,1.}){
                    const double offset=margin*side;
                    if(P1_CHECK(x0-offset*std::sin(h),y0+offset*std::cos(h),h,station,true))return true;
                }
                return false;
            };
            if(fail(x,y,yaw,along))return collision();
            if(i){
                const auto &prev=seg[i-1];
                double dx=prev.x-p.x,dy=prev.y-p.y;
                double h=yaw+.5*std::remainder(prev.yaw-p.yaw,2*M_PI);
                double station=is_layer2?1.:along-.5*std::hypot(dx,dy);
                if(fail(x+.5*(cyaw*dx+syaw*dy),y+.5*(-syaw*dx+cyaw*dy),h,station))return collision();
            }
        }''')
(cwd/'p2_terrain.cpp').write_text(s)
(cwd/'p2_turn.cpp').write_text(source('turn'))
s=source('main')
s=replace(s,'for(int mode=0;mode<3;mode++) for(int pad : {0,1})','for(int mode=0;mode<5;mode++) for(int pad : {1})')
s=replace(s,'audit::begin(mode,true);','''audit::begin(1,true);
                    auto raw=grid->data;
                    for(int c=0;c<100;c++){raw[first*100+c]=0;raw[(first+n-1)*100+c]=0;}
                    dual::plan.init(raw,raw,-15,info.origin.position.y,info.resolution,0,0,0);
                    dual::plan.select(mode,true);''')
s=replace(s,'if (!std::getenv("HISTORIC")) {','''bool historic=std::getenv("HISTORIC")!=nullptr;
            int paired=1;
            if(!historic){''')
a=s.index('            std::vector<int8_t> original=')
b=s.index('            planner.LocalMapCallback(grid);',a)
s=s[:a]+'''            }else{
                grid->header.stamp=rclcpp::Time(1000000000LL,RCL_ROS_TIME);
                planner.has_terrain_normals_=false;
                // For missing/legacy historical inputs the single token 0 marks fallback.
                if(std::getenv("UNPAIRED")) paired=0;
                else throw std::runtime_error("use paired historical stream");
            }
            if(historic && !(std::cin>>paired))throw std::runtime_error("missing status");
            if(paired){
                auto raw=grid->data, native=grid->data;
                const auto read=[&](auto &data){
                    for(auto &v:data){int k;if(!(std::cin>>k)||k< -1||k>100)throw std::runtime_error("bad cell");v=k;}
                };
                read(raw);
                double x,y,angle;
                int valid;
                if(!(std::cin>>valid>>x>>y>>angle)||valid!=1)throw std::runtime_error("bad transform");
                read(native);
                dual::plan.init(raw,native,info.origin.position.x,info.origin.position.y,info.resolution,x,y,angle);
            }
''' +s[b:]
s=s.replace('                if(std::getenv("UNPAIRED")) paired=0;\n                else throw std::runtime_error("use paired historical stream");','                paired=0;')
s=replace(s,'for(int mode=0;mode<3;++mode) {','''for(int mode=0;mode<5;++mode) {
                dual::plan.select(mode,paired);''')
s=replace(s,'audit::begin(mode,std::abs(vehicle.u)<=.03 && std::abs(vehicle.w)<=.05);','''audit::begin(1,false);
                auto started=std::chrono::steady_clock::now();''')
s=replace(s,'                std::cout << std::setprecision(10) << sec','''                double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-started).count();
                std::cout << std::setprecision(10) << sec''')
s=replace(s,'for(auto &r:audit::rounds) r.print();','''for(auto &r:audit::rounds) r.print();
                std::cout << ' ' << ms << ' ' << paired;
                if(planner.terrain_grid_!=grid->data ||
                   planner.FrontObstacleInStoppingSweep(std::abs(vehicle.u),vehicle.w,nullptr)!=brake)
                     throw std::runtime_error("protected layer changed");''')
s=replace(s,'                        for (const auto &p:planner.path_pdt)', '''                    std::cout << ' ' << profile.speed;
                    for (const auto &p:planner.path_pdt)''')
s=replace(s,'audit::enabled=false;','audit::enabled=false; dual::plan.active=false;')
s=replace(s,'for(int mode=0;mode<5;','for(int mode=0;mode<6;',2)
s=replace(s,'                dual::plan.select(mode,paired);','''                if(std::getenv("P2_ONLY_EDGE") && mode!=5)continue;
                dual::plan.select(mode,paired);''')
s=replace(s,'<<turn<<','''<<turn<<","<<planner.FrontObstacleInStoppingSweep(0.,0.,nullptr)
                             <<","<<planner.FrontObstacleInStoppingSweep(.20,0.,nullptr)<<''')
(cwd/'p2_main.cpp').write_text(s)
cm=cwd/'CMakeFiles/curve_replay.dir'
flags=[]
for line in (cm/'flags.make').read_text().splitlines():
    if line.startswith('CXX_'):flags.extend(shlex.split(line.split(' = ',1)[1]))
def build(name):
    subprocess.run(['c++',*flags,'-I',str(here),'-I',str(p1),'-c',name+'.cpp','-o',name+'.o'],cwd=cwd,check=True)
with concurrent.futures.ThreadPoolExecutor(max_workers=3) as pool:
    list(pool.map(build,['p2_terrain','p2_main','p2_turn']))
link=shlex.split((cm/'link.txt').read_text())
for obj,name in [('test/curve_replay','p2_main'),('src/terrain_trajectory','p2_terrain'),('src/start_turn','p2_turn')]:
    link[link.index('CMakeFiles/curve_replay.dir/'+obj+'.cpp.o')]=name+'.o'
link[link.index('libfrenet_lattice.a')]='p1_geom.o'
link[link.index('-o')+1]='p2_replay'
subprocess.run(link,cwd=cwd,check=True)
