"""Compile a separate offline test executable using the existing CMake object files."""
import shlex,sys,subprocess
from pathlib import Path
cwd=Path(sys.argv[1]).resolve()
s=(cwd/'normals.cpp').read_text()
s='#include "lattice_planner/alignment_probe.hpp"\n'+s
begin=s.index('        double sec;',s.index('    static void run('))
s=s[:begin]+'''        if (std::getenv("WALL_TEST")) {
            info.width=info.height=100;
            info.resolution=.30f;
            info.origin.position.x=-15;
            grid->header.stamp=rclcpp::Time(1000000000LL,RCL_ROS_TIME);
            vehicle={0,0,0,0,0};
            std::vector<PathNode> straight;
            for(int i=0;i<=80;++i) straight.push_back({.05f*i,0,.05f*i,0,0});
            for(int pad : {0,1}) for(int n=2;n<=8;++n) {
                // Two parallel rows of hard cells, each padded by 'pad' cells inward.
                const int first=50-n/2;
                grid->data.assign(10000,0);
                for(int c=0;c<100;++c) for(int j=0;j<=pad;++j) {
                    grid->data[(first-1+j)*100+c]=100;
                    grid->data[(first+n-j)*100+c]=100;
                }
                for(int shift=-30;shift<=30;++shift) {
                    info.origin.position.y=-(first+n*.5)*info.resolution+shift*.01;
                    planner.LocalMapCallback(grid);
                    if(!planner.map_flag) throw std::runtime_error("wall rejected");
                    const bool terrain=planner.EvaluateTerrain(straight,0,false,false).speed>0;
                    const bool normal=planner.StartTurnSweepClear(straight,0,false);
                    const bool slow=planner.StartTurnSweepClear(straight,0,true);
                    scout_hardware::SweepDiagnostics diag;
                    scout_hardware::AlignmentProbe probe;
                    const bool turn=scout_hardware::alignmentClear(grid->data,100,100,-15,
                        info.origin.position.y,info.resolution,0,0,0,M_PI,.905,true,diag,probe,.50,.50,0,0);
                    std::cout<<pad<<","<<n<<","<<shift<<","<<(terrain&&normal)<<","<<(terrain&&slow)<<","<<turn<<"\\n";
                }
            }
            return;
        }
''' +s[begin:]
start=s.index('            planner.LocalMapCallback(grid);',s.index('planner.has_terrain_normals_=true;'))
end=s.index('        if (!std::cin.eof())',start)
s=s[:start]+'''            std::vector<int8_t> original=grid->data;
            for (auto & v : original) {
                int value;
                if (!(std::cin>>value) || value < -1 || value>100) throw std::runtime_error("bad original");
                v=value;
            }
            auto inflated=grid->data;
            for (int variant=0; variant<8; ++variant) {
                const bool symmetric=variant==4 || variant==5;
                planner.OBS_DIS=symmetric?.34f:.30f;
                planner.collision_circle_spacing=symmetric?.18f:.325f;
                planner.rear_collision_circle_spacing=symmetric?.18f:.12f;
                planner.front_obstacle_tracking_margin_m_=(variant==2 || variant==3)?0.:(variant==6?.10:variant==7?.30:.18);
                grid->data=(variant%2 ? original : inflated);
                planner.LocalMapCallback(grid);
                if (!planner.map_flag || !planner.GetLocalPath()) throw std::runtime_error("invalid frame");
                planner.enable_slow_curve_retry_=true;
                planner.have_terrain_offset_=false;
                planner.previous_terrain_path_.clear();
                planner.slow_curve_active_=false;
                planner.path_pdt.clear();
                planner.path_pdt_veh.clear();
                const bool blocked=planner.FrontObstacleInStoppingSweep(0,0,nullptr);
                const bool ok=!blocked && planner.SelectFrenetTrajectory();
                std::cout << std::setprecision(10) << sec << ' ' << variant << ' '
                          << (blocked?"blocked":!ok?"failed":planner.slow_curve_active_?"slow":"normal");
                if (ok) {
                    const bool slow=planner.slow_curve_active_;
                    const auto profile=planner.EvaluateTerrain(planner.path_pdt_veh,0,true,slow);
                    if (!(profile.speed>0) || !planner.StartTurnSweepClear(planner.path_pdt,0,slow))
                        throw std::runtime_error("profile or sweep invalid");
                    for(const auto & point:planner.path_pdt) std::cout << ' ' << point.x << ' ' << point.y << ' ' << point.phi;
                }
                std::cout << '\\n';
            }
        }
''' +s[end:]
driver=cwd/'clearance.cpp'
driver.write_text(s)
cm=cwd/'CMakeFiles/curve_replay.dir'
opts=[]
for line in (cm/'flags.make').read_text().splitlines():
    if line.startswith('CXX_'):opts.extend(shlex.split(line.split(' = ',1)[1]))
subprocess.run(['c++',*opts,'-c',str(driver),'-o','clearance.o'],cwd=cwd,check=True)
link=shlex.split((cm/'link.txt').read_text())
link[link.index('CMakeFiles/curve_replay.dir/test/curve_replay.cpp.o')]='clearance.o'
link[link.index('-o')+1]='clearance_replay'
subprocess.run(link,cwd=cwd,check=True)
