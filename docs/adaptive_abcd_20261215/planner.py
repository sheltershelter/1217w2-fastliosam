from pathlib import Path
import os
p=Path(os.environ['H'])/'p'
file=p/'test/curve_replay.cpp'
s='#include "lattice_planner/alignment_probe.hpp"\nextern int abcount;\n'+file.read_text()
s=s.replace('info.width != 100 || info.height != 100','!info.width || !info.height')
s=s[:s.index('            // ROS time does not advance')]+'''
            auto & field=planner.terrain_normal_map_;
            field.setGeometry({info.width*.3,info.height*.3},.3,
                {info.origin.position.x+info.width*.15,info.origin.position.y+info.height*.15});
            for (const auto * name : {"terrain_normal_x","terrain_normal_y","terrain_normal_z"}) {
                if (!field.exists(name)) field.add(name);
                auto & mat=field.get(name);
                for(int y=0;y<int(info.height);++y) for(int x=0;x<int(info.width);++x){
                    float val;
                    if (!(std::cin>>val)) throw std::runtime_error("invalid normal");
                    mat(info.width-1-x,info.height-1-y)=val < -2.f ? std::numeric_limits<float>::quiet_NaN() : val;
                }
            }
            planner.path_pdt.clear();planner.previous_terrain_path_.clear();
            planner.slow_curve_active_=false;planner.have_terrain_offset_=false;
            grid->header.stamp = rclcpp::Time(1000000000LL,RCL_ROS_TIME);
            planner.terrain_normal_stamp_=grid->header.stamp;
            planner.has_terrain_normals_=true;
'''+s[s.index('            planner.LocalMapCallback(grid);',s.index('            // ROS time does not advance')):]
a=s.index('            if (planner.near_index_ref_path')
b=s.index('            if (planner.FrontObstacle',a)
s=s[:a]+'''
            auto delta=std::remainder(a.phi-vehicle.yaw,2*M_PI);
            auto & p=planner;
            const double radius=p.OBS_DIS+std::max(p.collision_circle_spacing,p.rear_collision_circle_spacing)+p.front_obstacle_tracking_margin_m_+.10;
            scout_hardware::SweepDiagnostics report;
            scout_hardware::AlignmentProbe probe;
            bool aligned=scout_hardware::alignmentClear(p.terrain_grid_,p.map_rows,p.map_cols,p.map_o_x,p.map_o_y,p.map_res,
                0,0,0,delta,radius,p.alignment_four_disks_,report,probe,p.alignment_high_cost_radius_m_,
                p.alignment_max_drift_m_,0,0,p.alignment_allow_partial_unknown_);
            std::cout<<p.path_local.back().s<<" ";
            if(p.near_index_ref_path<=1 && std::abs(delta)>35*M_PI/180){
              std::cout<<(aligned?"align_clear":"align_block")<<std::endl;continue;
            }
            abcount=0;
'''+s[b:]
s=s.replace('for (bool enabled : {false,true})','for (bool enabled : {true})')
a=s.index('                double k=0, vmax')
b=s.index("            std::cout << '\\n';",a)
s=s[:a]+'''                std::cout<<(ok?"ok":"empty")<<" "<<abcount<<" "<<elapsed<<" "<<slow;
                if(ok) {
                   auto profile=planner.EvaluateTerrain(planner.path_pdt_veh,0,true,slow);
                   std::cout<<" "<<profile.speed;
                   for(auto & pt:planner.path_pdt) std::cout<<" "<<pt.x<<" "<<pt.y;
                }
            }
'''+s[b:]
file.write_text(s)
f=p/'src/terrain_trajectory.cpp'
s=f.read_text().replace('if (!std::isfinite(c.cost)) continue;', 'if (!std::isfinite(c.cost)) continue; ++abcount;')
f.write_text('int abcount=0;\n'+s)
