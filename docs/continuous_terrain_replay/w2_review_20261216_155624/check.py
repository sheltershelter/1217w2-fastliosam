from base import *
out=Path(__file__).parent
logs=sorted((ts(m.stamp),m.name,m.msg) for _,m in load('rosout'))
with open(out/'logs.txt','w') as f:
 for t,n,msg in logs:print(fmt(t),n,msg,file=f)
print(Counter(n for t,n,msg in logs))
for i,t,e,g in groups():
 print(i,xy(pos(t)).round(2),xy(pos(e)).round(2),Counter((m['state'],m['stop_reason']) for r,m in subset(met,t,e)).most_common(6))
for t,m in load('chassis/state'):
 if json.loads(m.data)['state']=='STATUS_TIMEOUT':print(fmt(t),m.data[:100])
