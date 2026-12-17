from pathlib import Path
import os
p=Path(os.environ['P']);o=Path(os.environ['O'])
s=(p/'maps.py').read_text()
s=s.replace('meta={};','from window import Window\nselector=Window()\nmeta={};')
s=s.replace("guard='--guard' in sys.argv","guard=True").replace("'guard' if guard else k","'forced' if '--forced' in sys.argv else k")
s=s.replace(' shapes=[A,B,geom(turn),geom(predictive)]',''' fixed=geom(turn)
 adaptive=selector.update(t/1e9,v,w,pivot or abs(angle)>.61)
 if '--forced' in sys.argv:
  fixed=adaptive=[80,80,-40,-40] if abs(v)<.08 and not pivot else fixed
 shapes=[A,fixed,fixed,adaptive]''')
s=s.replace('print(t,*m[\'shapes\'][i],file=f)',"print(t,*m['shapes'][i],min(i,2),file=f)")
s=s.replace('  if repeat:', '''  if k=='141441' and 'forced' not in str(dest):assert np.array_equal(out['D'],out['A'])
  if repeat:''')
s=s.replace("'guard' if guard else 'repeat' if repeat else 'curves' if stress else k","'forced' if '--forced' in sys.argv else k")
(o/'maps.py').write_text(s)
