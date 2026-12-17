"""Instrument temporary copies only. Reuse the test target's existing include flags and object files."""
import shlex,sys,subprocess,concurrent.futures
from pathlib import Path
here=Path(__file__).resolve().parent
src=here.parents[2]/'src/planning/local_planning/src'
cwd=Path(sys.argv[1]).resolve()
cm=cwd/'CMakeFiles/curve_replay.dir'
flags=[]
for line in (cm/'flags.make').read_text().splitlines():
    if line.startswith('CXX_'):flags.extend(shlex.split(line.split(' = ',1)[1]))
def one(s,key,value):
    assert s.count(key)==1,(key,s.count(key))
    return s.replace(key,value)
def save(name,s):
    (cwd/(name+'.cpp')).write_text('#include "probe.hpp"\n'+s)
s=(src/'frenet_lattice.cpp').read_text()
s=one(s,'cfg.min_folding_margin) || std::abs(p.kappa)>cfg.max_curvature) break;', '''cfg.min_folding_margin)) {++audit::r->fold;break;}
        if (std::abs(p.kappa)>cfg.max_curvature) {++audit::r->curv; break;}''')
s=one(s,'if (ds<1e-6) break;','if (ds<1e-6) {++audit::r->degenerate;break;}')
s=one(s,'if (std::abs(dk)>cfg.max_dkappa_ds) break;', 'if (std::abs(dk)>cfg.max_dkappa_ds) {++audit::r->dk; break;}')
s=one(s,'if (remaining<.25) return result;', 'if (remaining<.25) {++audit::r->early;return result;}')
s=one(s,'if (!sampleSegmentFromRefs(refs,from','++(second?audit::r->l2:audit::r->l1);\n        if (!sampleSegmentFromRefs(refs,from')
s=one(s,'cfg.max_lateral_step_m+1e-9) continue;', 'cfg.max_lateral_step_m+1e-9) {++audit::r->step;continue;}')
s=one(s,'        return true;\n    };\n    std::vector<CandidatePath> first;', '        ++audit::r->pass;return true;\n    };\n    std::vector<CandidatePath> first;')
save('p1_geom',s)
s=(src/'start_turn.cpp').read_text()
a=s.index('bool Lattice::StartTurnSweepClear');b=s.index('bool Lattice::SelectStartTurn')
t=s[a:b].replace('FootprintBlocked(0.0f, 0.0f, 0.0f)','P1_CHECK(0.0f,0.0f,0.0f,0.,false)').replace('FootprintBlocked(vx, vy, relative_yaw)','P1_CHECK(vx,vy,relative_yaw,station,false)')
t=one(t,'FootprintBlocked(vx - offset','P1_CHECK(vx - offset')
t=one(t,'relative_yaw))\n                return true;', 'relative_yaw,station,true)) {audit::r->shifted=true;return true;}')
save('p1_turn',s[:a]+t+s[b:])
s=(src/'terrain_trajectory.cpp').read_text()
s=one(s,'FootprintBlocked(p.x, p.y, p.phi)','P1_CHECK(p.x,p.y,p.phi,p.s-path[first].s,false)')
a=s.index('frenet_lattice::EdgeEval Lattice::EvaluateFrenetEdgeQuick');b=s.index('void Lattice::FrenetWorldToVehicle')
t=s[a:b]
t=one(t,'    for (std::size_t i = 0; i < seg.size(); ++i) {','''    double along=is_layer2?1.:0.;
    for (std::size_t i = 0; i < seg.size(); ++i) {
        if(i)along+=std::hypot(seg[i].x-seg[i-1].x,seg[i].y-seg[i-1].y);
        auto collision=[&](){
            if(!is_layer2 && i==0)++audit::r->start;
            else {++audit::r->travel; if(along<=.500001 && !is_layer2)++audit::r->near05;
                  if(along<=1.000001 && !is_layer2)++audit::r->near1;}
            return frenet_lattice::EdgeEval{};
        };''')
t=one(t,'if (FootprintBlocked(x, y, yaw)) return {};','if (P1_CHECK(x,y,yaw,along,false)) return collision();')
t=one(t,'if (cost >= terrain_cost::hard_min) return {};','if (cost >= terrain_cost::hard_min) return collision();')
t=one(t,'terrain_slope_params_.max_pitch_rad) return {};','terrain_slope_params_.max_pitch_rad) {++audit::r->slope;return {};}')
s=s[:a]+t+s[b:]
s=one(s,'        frenet_lattice::RefPoint start;', '''        audit::r=&audit::rounds[!slow?0:cfg.layer1_length_m>3?1:2];
        ++audit::r->calls;
        frenet_lattice::RefPoint start;''')
s=one(s,'                    return frenet_lattice::EdgeEval{};', '                    {++audit::r->terminal;return frenet_lattice::EdgeEval{};}')
s=one(s,'        geometry_rejected += plan.pruned_geom;', '''        auto &z=*audit::r;
        if(plan.pruned_geom!=size_t(z.fold+z.curv+z.dk+z.degenerate))throw std::runtime_error("geometry mismatch");
        z.other=int(plan.pruned_eval)-z.start-z.travel-z.slope-z.terminal;
        z.candidates=plan.candidates.size();
        geometry_rejected += plan.pruned_geom;''')
s=one(s,'origin.y) > 0.05) continue;', 'origin.y) > 0.05) {++z.join;continue;}')
s=one(s,'if (!StartTurnSweepClear(c.map, 0, slow)) { ++final_rejected;', '''z.shifted=false;
            if (!StartTurnSweepClear(c.map, 0, slow)) { ++(z.shifted?z.lateral:z.center); ++final_rejected;''')
s=one(s,'if (profile.speed <= 0.0) { ++final_rejected;', 'if (profile.speed <= 0.0) { ++z.profile; ++final_rejected;')
s=one(s,'if (!std::isfinite(c.cost)) continue;', 'if (!std::isfinite(c.cost)) {++z.profile; continue;} ++z.accepted;')
save('p1_terrain',s)
s=(cwd/'clearance.cpp').read_text()
s=one(s,'            for(int pad : {0,1})','''            for(int mode=0;mode<3;mode++) for(int pad : {0,1})''')
s=one(s,'                    const bool terrain=', '''                    audit::begin(mode,true);
                    const bool terrain=''')
s=one(s,'std::cout<<pad<<","','std::cout<<mode<<","<<pad<<","')
a=s.index('            int age;')
b=s.index('            auto inflated=',a)
c=s.index('        if (!std::cin.eof())',b)
s=s[:a]+'''            if (!std::getenv("HISTORIC")) {
''' +s[a:b]+'''            } else {
                planner.has_terrain_normals_=false;
                grid->header.stamp=rclcpp::Time(1000000000LL,RCL_ROS_TIME);
            }
            planner.LocalMapCallback(grid);
            if(!planner.map_flag)throw std::runtime_error("bad grid");
            const bool local=planner.GetLocalPath();
            const bool alignment=local && planner.near_index_ref_path<=1 &&
                std::abs(std::remainder(planner.path_local.front().phi-vehicle.yaw,2*M_PI))>35*M_PI/180;
            const bool brake=planner.FrontObstacleInStoppingSweep(std::abs(vehicle.u),vehicle.w,nullptr);
            for(int mode=0;mode<3;++mode) {
                planner.enable_slow_curve_retry_=true;
                planner.have_terrain_offset_=false;
                planner.previous_terrain_path_.clear();
                planner.slow_curve_active_=false;
                planner.path_pdt.clear();
                planner.path_pdt_veh.clear();
                audit::begin(mode,std::abs(vehicle.u)<=.03 && std::abs(vehicle.w)<=.05);
                const bool ok=local && !alignment && !brake && planner.SelectFrenetTrajectory();
                std::cout << std::setprecision(10) << sec << ' ' << mode << ' '
                          << (!local?"short":alignment?"alignment":brake?"blocked":!ok?"failed":
                              planner.slow_curve_active_?"slow":"normal");
                for(auto &r:audit::rounds) r.print();
                if(ok) {
                    const bool slow=planner.slow_curve_active_;
                    const auto profile=planner.EvaluateTerrain(planner.path_pdt_veh,0,true,slow);
                    if (!(profile.speed>0) || !planner.StartTurnSweepClear(planner.path_pdt,0,slow))
                        throw std::runtime_error("profile or sweep invalid");
                        for (const auto &p:planner.path_pdt)std::cout << ' ' << p.x << ' ' << p.y << ' ' << p.phi;
                }
                audit::enabled=false;
                std::cout << '\\n';
            }
        }
''' +s[c:]
save('p1_main',s)
def build(name):
    subprocess.run(['c++',*flags,'-I',str(here),'-c',name+'.cpp','-o',name+'.o'],cwd=cwd,check=True)
with concurrent.futures.ThreadPoolExecutor(max_workers=3) as pool:
    list(pool.map(build,['p1_geom','p1_terrain','p1_main','p1_turn']))
link=shlex.split((cm/'link.txt').read_text())
for obj,name in [('test/curve_replay','p1_main'),('src/terrain_trajectory','p1_terrain'),('src/start_turn','p1_turn')]:
    link[link.index('CMakeFiles/curve_replay.dir/'+obj+'.cpp.o')]=name+'.o'
link[link.index('libfrenet_lattice.a')]='p1_geom.o'
link[link.index('-o')+1]='p1_replay'
subprocess.run(link,cwd=cwd,check=True)
