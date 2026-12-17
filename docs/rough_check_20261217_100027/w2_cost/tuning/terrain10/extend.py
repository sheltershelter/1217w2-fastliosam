from pathlib import Path
s=Path('terrain10/speed.py').read_text()
s=s[:s.index('for st,en in')] + """for st,en in [(506,537)]:
 good=(tq>=st)&(tq<=en)
 p=(tr[good,1:4]+Rotation.from_quat(tr[good,4:]).apply([.1273,0,-.2511666667]))[:,:2]
""" +s[s.index(' s0='):]
s=s.replace("terrain10/limits.csv","terrain10/extended.csv").replace('assert costs.min()>=0 and costs.max()<=98','''if costs.min()<0 or costs.max()>98:
   print("blocked at",np.interp(u,s0,tq[good]),pt)
   raise SystemExit(2)''').replace('wr.writerow([st,s[i]', 'wr.writerow([np.interp(s[i],s0,tq[good]),s[i]').replace("['route','s'","['time','s'")
exec(s)
