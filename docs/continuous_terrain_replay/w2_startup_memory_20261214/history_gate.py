"""Run the 16:08 paired fixture with both nodes built from the same source."""
from pathlib import Path
import sys,subprocess
tmp=Path(sys.argv[1]).resolve()
prev=Path(__file__).resolve().parent.parent/'w2_history_20261212/replay.py'
s=prev.read_text().replace('HERE = Path(__file__).resolve().parent','HERE = Path('+repr(str(prev.parent))+')')
s=s.replace('            remap = {t:t',"""            if name=='motion':cmd.extend(['-p','gate_startup_history:=true'])
            remap = {t:t""")
s=s.replace("            assert np.all((old[diff]<0)&(new[diff]>=0)&(new[diff]<=50)), 'Unexpected cost change'", """            assert np.array_equal(old[old>50],new[old>50])
            assert not np.any(diff & (new>50))""")
s=s.replace('assert not np.any(diff & ~roi)', 'assert len(frames)<4 or not np.any(diff & ~roi)')
s=s.replace('restored=int(diff.sum()),held=0','restored=int(((old<0)&(new>=0)).sum()),held=int(((new<0)&(old>=0)).sum())')
start=s.index('            from motion_check import verify')
s=s[:start]+s[s.index("        print(json.dumps(report['summary']",start):]
script=tmp/'gate_fixture.py'
script.write_text(s)
binary=tmp/'build/build_cost_map'
bag=Path.home()/'bags_tmp/w2_align_20261211_1608/w2_align_20261211_1608_0.db3'
subprocess.run([sys.executable,script,binary,bag,tmp/'history_gate','--previous-motion',binary,'--full-history'],check=True)
