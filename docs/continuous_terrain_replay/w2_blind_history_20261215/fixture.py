"""Build a temporary observer on the exact veto path; it never changes planner inputs."""
from pathlib import Path
import sys, subprocess, shlex
base = Path(__file__).resolve().parent.parent
tmp = Path(sys.argv[1]).resolve()
build = Path(sys.argv[2]).resolve()
tmp.mkdir(parents=True,exist_ok=True)
src = Path('src/planning/grid_cost_map/src/temporal_ground_prior.cpp').read_text()
def insert(marker, text):
    global src
    assert src.count(marker) == 1, marker
    src = src.replace(marker, text + '\n' + marker)
insert('  const int64_t clock =', '''  static std::ofstream out(std::getenv("VETO_TRACE"));
  out.precision(17);
  if (!out) throw std::runtime_error("no trace");''')
insert('    if (tentative && now', '''    if (!waiting && p.x() < 0 && p.x() >= -3 && std::abs(p.y()) <= 2.5)
      out << "H," << now << ',' << key.first << ',' << key.second << ',' << p.x() << ',' << p.y() << std::endl;''')
insert('  if (dynamic) {\n    temporal_obstacle::Ground', '''  if (pose) {
    const auto q = pose->getRotation();
    const auto t = pose->getOrigin();
    out << "T," << now << ',' << trusted << ',' << t.x() << ',' << t.y() << ',' << t.z()
        << ',' << q.x() << ',' << q.y() << ',' << q.z() << ',' << q.w() << std::endl;
  }''')
insert('      veto = true;\n    });', '''      if (trusted && can_review && permit_fill && p.x() < 0) {
        const auto center = world_key(p.x(),p.y());
        out << "V," << now << ',' << std::lround(p.x() / local_map_res_ + 49.5)
            << ',' << std::lround(p.y() / local_map_res_ + 49.5) << ',' << cost
            << ',' << cell.first << ',' << cell.second << ',' << (center == cell)
            << ',' << e.blocked << ',' << e.hard << ',' << e.obstacle.last
            << ',' << e.obstacle.confirmed << ',' << e.obstacle.uncertain << ',' << e.departed << std::endl;
      }''')
insert('      obstacle_memory_.clear();\n    }\n    if (action', '''      out << "R," << now << std::endl;''')
insert('  int hard_count =', '''  out << "E," << now << ',' << obstacle_memory_.overflow() << std::endl;''')
code = tmp/'trace.cpp'
code.write_text('#include <fstream>\n' + src)
cm = build/'CMakeFiles/build_cost_map.dir'
opts = [arg for line in (cm/'flags.make').read_text().splitlines() if line.startswith('CXX_') for arg in shlex.split(line.split(' = ',1)[1])]
obj = str(tmp/'trace.o')
subprocess.run(['c++', *opts, '-c', str(code), '-o', obj], cwd=build, check=True)
link = shlex.split((cm/'link.txt').read_text())
link[link.index('CMakeFiles/build_cost_map.dir/src/temporal_ground_prior.cpp.o')] = obj
link[link.index('-o')+1] = str(tmp/'observer')
subprocess.run(link, cwd=build, check=True)

# Use the previous pair of localhost fixtures. Compare every map to the unchanged
# startup-gated control, with the same gated binary on both sides apart from logging.
prev = base/'w2_startup_memory_20261214'
s = (prev/'map_ab.py').read_text()
s = s.replace("variants=['installed','source','gated']", "variants=['control','gated']")
s = s.replace("if k=='gated':cmd+=", "if k=='gated':cmd[0]=str(H/'observer')\n  if k in variants:cmd+=")
s = s.replace(" assert np.array_equal(arr[:,1]>=99,arr[:,2]>=99)", " assert np.array_equal(arr[:,0],arr[:,1])")
(tmp/'primary.py').write_text(s)
prev = base/'w2_history_20261212/replay.py'
s = prev.read_text().replace('HERE = Path(__file__).resolve().parent','HERE = Path('+repr(str(prev.parent))+')')
s = s.replace('            remap = {t:t',"""            cmd.extend(['-p','gate_startup_history:=true'])
            remap = {t:t""")
s = s.replace('        frames=[]', '        frames=[]; snapshots=[]; stamps=[]')
s = s.replace('            diff=new!=old','''            assert np.array_equal(new,old)
            snapshots.append(old.astype(np.int8))
            stamps.append(st)
            diff=new!=old''')
s = s[:s.index('            from motion_check import verify')] + """            np.savez(args.out/'grids.npz', t=stamps, maps=snapshots)
""" + s[s.index("        print(json.dumps(report['summary']"):]
(tmp/'secondary.py').write_text(s)
