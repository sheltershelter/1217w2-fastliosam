import pathlib,os,subprocess,shlex
w=pathlib.Path(os.environ['W'])
f=w/'src/IMU_Processing.hpp'
s=f.read_text();assert s.count('init_state.rot = q_init;')==1
f.write_text(s.replace('init_state.rot = q_init;', '''init_state.rot = q_init;
    if (std::getenv("TEST_R")) {
       double r=std::stod(std::getenv("TEST_R")),p=std::stod(std::getenv("TEST_P"));
       init_state.rot=(Eigen::AngleAxisd(p,V3D::UnitY())*Eigen::AngleAxisd(r,V3D::UnitX())).toRotationMatrix();
    }
    std::cerr<<"TEST_INIT "<<N<<" mean "<<mean_acc.transpose()<<" r_wb_row3 "<<init_state.rot.row(2)<<std::endl;'''))
f=w/'src/laserMapping.cpp'
s=f.read_text();f.write_text(s.replace('if (map_trace.is_open()) {','''if (map_trace.is_open()) {
        static std::ofstream diag("filter.csv");
        diag<<std::fixed<<std::setprecision(9)<<lidar_end_time<<","<<state_point.ba[0]<<","<<state_point.ba[1]<<","<<state_point.ba[2]<<","<<state_point.rot(2,0)<<","<<state_point.rot(2,1)<<","<<state_point.rot(2,2)<<","<<state_point.pos[2]<<"\\n";'''))
flags=sum([shlex.split(l.split(' = ',1)[1]) for l in (w/'flags.make').read_text().splitlines() if l.startswith('CXX_')],[])
flags=[v if not v.startswith('-DROOT_DIR') else '-DROOT_DIR="'+str(w)+'/"' for v in flags]
subprocess.run(['/usr/bin/c++',*flags,'-c',str(f),'-o',str(w/'laser.o')],check=True)
a=shlex.split((w/'link.txt').read_text())
a[a.index('-o')+1]=str(w/'mapper')
a[a.index('CMakeFiles/fastlio_mapping.dir/src/laserMapping.cpp.o')]=str(w/'laser.o')
subprocess.run(a,check=True)
