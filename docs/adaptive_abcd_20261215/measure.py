from pathlib import Path
import os,csv,json,numpy as np,sys
from collections import Counter
H=Path(os.environ['H']);O=Path(__file__).parent
def savecsv(filename,rows):
 with open(O/filename,'w') as f:
  wr=csv.DictWriter(f,fieldnames=rows[0]);wr.writeheader();wr.writerows(rows)
def perf(k):
 d=H/k;meta=json.load(open(d/'frames.json'))
 benches={j:{t:list(map(float,row)) for t,*row in csv.reader(open(d/(j+'.csv')))} for j in 'ABCD'}
 assert all(list(b)==list(meta) for b in benches.values())
 out=[];prev={}
 for t,m in meta.items():
  with np.load(d/(t+'.npz')) as f:
   a=f['A']
   for j,label in enumerate('ABCD'):
    w,h,l,b=m['shapes'][j];grid=f[label];e=f[label+'e'];r=l+w;u=b+h
    x0,x1,y0,y1=max(-50,l),min(50,r),max(-50,b),min(50,u)
    am=a[y0+50:y1+50,x0+50:x1+50];gm=grid[y0-b:y1-b,x0-l:x1-l]
    yy,xx=np.mgrid[y0:y1,x0:x1]+.5
    core=(xx>=-10)&(xx<34)&(abs(yy)<20)
    assert core.sum()==44*40
    interior=(xx>=l+2)&(xx<r-2)&(yy>=b+2)&(yy<u-2)&(abs(xx)<48)&(abs(yy)<48)
    hard=(am>=99);loss=hard&(gm<99);gain=(~hard)&(gm>=99)
    wall,cpu,rss=benches[label][t]
    shape=(w,h,l,b);change=int(label in prev and prev[label]!=shape);prev[label]=shape
    out.append(dict(t=t,group=label,v=round(m['pose'][3],4),omega=round(m['pose'][4],4),goal=m['goal'],pivot=int(m['pivot']),bend=round(m['bend'],3),w=w,h=h,x0=l,y0=b,change=change,wall=wall,cpu=cpu,rss=rss,cells=w*h,measured=e.sum(),known=(grid>=0).sum(),a_hard=(a>=99).sum(),excluded=(a>=99).sum()-hard.sum(),newarea=(grid>=99).sum()-(gm>=99).sum(),overlap=hard.sum(),lost=loss.sum(),gain=gain.sum(),inner=((loss|gain)&interior).sum(),core_loss=(core&loss).sum(),core_gain=(core&gain).sum(),core_diff=((am!=gm)&core).sum(),core_hard=(hard&core).sum(),core_unknown=((gm<0)&core).sum(),core_observed=e[-20-b:20-b,-10-l:34-l].sum()))
 savecsv(k+'_maps.csv',out)
 results={}
 for label in 'ABCD':
  rows=[r for r in out if r['group']==label]
  def col(n):return np.array([a[n] for a in rows])
  def p(n,q):return round(float(np.percentile(col(n),q)),3)
  def sm(n):return int(col(n).sum())
  results[label]=dict(n=len(rows),cells=round(col('cells').mean()),observed=round(sm('measured')/sm('cells')*100,2),known=round(sm('known')/sm('cells')*100,2),wall50=p('wall',50),wall95=p('wall',95),cpu=round(float(col('cpu').mean()),3),rss=round(max(col('rss'))/1024,1),**{n:sm(n) for n in ['change','a_hard','excluded','newarea','overlap','lost','gain','inner','core_loss','core_gain','core_diff','core_hard','core_observed','core_unknown']})
  print(k,label,*results[label].values(),flush=True)
 (O/(k+'_maps.json')).write_text(json.dumps(results,indent=2))
if __name__=='__main__':
 for arg in sys.argv[1:]:perf(arg)
