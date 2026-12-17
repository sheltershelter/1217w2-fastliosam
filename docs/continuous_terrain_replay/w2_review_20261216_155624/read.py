from analyze import *
import pickle
d=read('155624')
for k,v in d.items():
 print(k,len(v),str(v[0][1])[:1000] if k in ['/tracking/metrics','/tracking/input_timing','/local_planning/input_timing','/ins/heading_invalid','/local_planning/navigation_fallback','/chassis/state'] else '')
 if k=='/local_planning/curve_profiled_path':print(v[0][1].get_fields_and_field_types())
for name in d:
 with open(Path(sys.argv[1])/(name.replace('/','_')+'.bin'),'wb')as f:
  pickle.dump(d[name],f,protocol=5)
