"""Temporary solver. Only the soft distance term sees an alternative distance transform."""
import sys,shlex,subprocess
from pathlib import Path
cwd=Path(sys.argv[1]).resolve()
s=(cwd/'clearance.cpp').read_text()
a=s.index('            std::vector<int8_t> original')
b=s.index('                planner.LocalMapCallback',a)
s=s[:a]+'''            std::vector<int8_t> baseline=grid->data, candidate=baseline;
            for(auto & v:candidate){int value;if(!(std::cin>>value))throw std::runtime_error("missing candidate");v=value;}
            int n; std::cin>>n;
            std::vector<int> mask(n);
            for(auto & j:mask)std::cin>>j;
            for(int variant=0;variant<3;++variant){
                grid->data=variant?candidate:baseline;
'''+s[b:]
s=s.replace('                planner.enable_slow_curve_retry_=true;', '''                extern cv::Mat ab_score_distance;
                ab_score_distance=planner.image_dis;
                cv::Mat modified=planner.image_map.clone(), filtered;
                for(int j:mask)modified.at<unsigned char>(99-j/100,j%100)=255;
                cv::distanceTransform(modified,filtered,cv::DIST_L2,5,CV_32FC1);
                if(variant==2)ab_score_distance=filtered;
                planner.enable_slow_curve_retry_=true;''')
i=s.index('                    for(const auto & point:planner.path_pdt) std::cout')
s=s[:i]+'''                    ab_score_distance=planner.image_dis;
                    const auto actual=planner.EvaluateTerrain(planner.path_pdt_veh,0,true,slow);
                    ab_score_distance=filtered;
                    const auto alt=planner.EvaluateTerrain(planner.path_pdt_veh,0,true,slow);
                    if(actual.speeds!=alt.speeds || alt.cost>actual.cost+1e-5)throw std::runtime_error("speed or score discrepancy");
                    std::cout << " " << actual.speed << " " << actual.cost << " " << alt.cost;
'''+s[i:]
(cwd/'audit.cpp').write_text(s)
src=Path('src/planning/local_planning/src/terrain_trajectory.cpp').read_text()
assert src.count('image_dis.at<float>')==2
(cwd/'audit_terrain.cpp').write_text('#include <opencv2/core.hpp>\ncv::Mat ab_score_distance;\n'+src.replace('image_dis.at<float>','ab_score_distance.at<float>'))
cm=cwd/'CMakeFiles/curve_replay.dir'
opts=[e for line in (cm/'flags.make').read_text().splitlines() if line.startswith('CXX_') for e in shlex.split(line.split(' = ',1)[1])]
link=shlex.split((cm/'link.txt').read_text())
for src,obj in [('audit','test/curve_replay'),('audit_terrain','src/terrain_trajectory')]:
 subprocess.run(['c++',*opts,'-c',src+'.cpp','-o',src+'.o'],cwd=cwd,check=True)
 link[link.index('CMakeFiles/curve_replay.dir/'+obj+'.cpp.o')]=src+'.o'
link[link.index('-o')+1]='audit'
subprocess.run(link,cwd=cwd,check=True)
