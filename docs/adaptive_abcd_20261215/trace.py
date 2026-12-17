from pathlib import Path
import os
h=Path(os.environ['H'])
f=h/'g/src/temporal_ground_prior.cpp'
s='#include <fstream>\n'+f.read_text()
s=s.replace('  const int64_t now =', '''  static std::ofstream trace(std::string(std::getenv("AB_BENCH"))+".trace");
  const int64_t now =''')
s=s.replace('    if (tentative && now >= oldest_hard)', '''    if(key.first>30&&key.first<90&&key.second>-60&&key.second<40)
      trace<<"H "<<now<<" "<<key.first<<" "<<key.second<<" "<<p.x()<<" "<<p.y()<<"\\n";
    if (tentative && now >= oldest_hard)''')
s=s.replace('      source = cell;', '''      if(now>=1796976636753975000LL&&now<=1796976637457438000LL&&p.x()>4.9&&p.y()>1.3)
        trace<<"V "<<now<<" "<<cell.first<<" "<<cell.second<<" "<<p.x()<<" "<<p.y()<<" "<<e.hard<<" "<<e.blocked<<" "<<e.obstacle.last<<" "<<cost<<std::endl;
      source = cell;''')
f.write_text(s)
