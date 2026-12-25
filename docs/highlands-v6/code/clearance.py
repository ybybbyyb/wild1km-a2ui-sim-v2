import os,json,numpy as np
from pathlib import Path
p=Path(os.environ['O'])/'data'
f=json.load(open(p/'record.json'));t=json.load(open(p/'trees.json'))
trees=np.array([[a['x'],a['y'],a['radius']] for a in t])
trace=[r for r in f['trace'] if r.get('goal')];gt=np.array([r['gt'][:2] for r in trace])
best=float('inf')
for i,(a,b) in enumerate(zip(gt,gt[1:])):
 u=b-a
 v=trees[:,:2]-a
 w=np.clip((v@u)/max(u@u,1e-20),0,1)
 sep=np.linalg.norm(v-w[:,None]*u,axis=1)-trees[:,2]-.5
 j=int(sep.argmin())
 if sep[j]<best:
  best=sep[j];r=dict(clearanceM=best,steps=[trace[i]['i'],trace[i+1]['i']],atSimT=trace[i]['t'],tree=t[j],robotXY=(a+u*w[j]).tolist(),samples=len(gt))
print(r);assert best>=0
json.dump(r,open(p/'clearance.json','w'),indent=2)
