import json,numpy as np
print('|录包|帧数|前向 m|任意回波 %|分类地面 %|带内 ≥3 点 %|二维支持 %|')
print('|---|---:|---:|---:|---:|---:|---:|')
data=[]
for k in ['1059','1118','140122','三组建图合计','1608','141441','141201']:
 if k.startswith('三'):
  n=sum(d['n'] for d in data)
  pct={key:np.average([d['pct'][key] for d in data],weights=[d['n'] for d in data],axis=0) for key in data[0]['pct']}
 else:
  d=json.load(open(k+'_strip.json'));data.append(d);n=d['n'];pct=d['pct']
 for i in range(2,5):
  print('|%s|%s|%s–%s|'%(k,n,5*i+5,5*i+10)+'|'.join('%.3f'%pct[z][i] for z in ('any','ground','three','spread'))+'|')
