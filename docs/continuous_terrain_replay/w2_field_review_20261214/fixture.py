"""Build a separate copy of the test driver, with recorded slope normals and map age."""
from pathlib import Path
import shlex,subprocess,sys
root=Path(__file__).resolve().parents[3]
cwd=Path(sys.argv[1]).resolve()
src=(root/'src/planning/local_planning/test/curve_replay.cpp').read_text()
key='            // ROS time does not advance'
assert src.count(key)==1
src=src[:src.index(key)]+'''            int age;
            if (!(std::cin>>age)) throw std::runtime_error("missing age");
            auto & field=planner.terrain_normal_map_;
            field.setGeometry({30.,30.},0.3);
            for (const auto * name : {"terrain_normal_x","terrain_normal_y","terrain_normal_z"}) {
                if (!field.exists(name)) field.add(name);
                auto & mat=field.get(name);
                for(int y=0;y<100;++y) for(int x=0;x<100;++x){
                    float val;
                    if (!(std::cin>>val)) throw std::runtime_error("invalid normal");
                    mat(99-x,99-y)=val < -2.f ? std::numeric_limits<float>::quiet_NaN() : val;
                }
            }
            grid->header.stamp=rclcpp::Time(1160000000LL-age,RCL_ROS_TIME);
            planner.terrain_normal_stamp_=grid->header.stamp;
            planner.has_terrain_normals_=true;
''' +src[src.index('            planner.LocalMapCallback(grid);',src.index(key)):]
driver=cwd/'normals.cpp'
driver.write_text(src)
cm=cwd/'CMakeFiles/curve_replay.dir'
opts=[]
for line in (cm/'flags.make').read_text().splitlines():
    if line.startswith('CXX_'):opts.extend(shlex.split(line.split(' = ',1)[1]))
subprocess.run(['c++',*opts,'-c',str(driver),'-o','normals.o'],cwd=cwd,check=True)
link=shlex.split((cm/'link.txt').read_text())
link[link.index('CMakeFiles/curve_replay.dir/test/curve_replay.cpp.o')]='normals.o'
link[link.index('-o')+1]='normals_replay'
subprocess.run(link,cwd=cwd,check=True)
