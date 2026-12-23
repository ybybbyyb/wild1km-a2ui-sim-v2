from masks import *
import os
root=Path(os.environ['u'])
def sample(a,t='u2'):
 b=np.fromfile(root/a,t).reshape(4001,3701)
 return b[np.floor(np.arange(1571)*2.5+25.5).astype(int)[:,None],np.floor(np.arange(1451)*2.5+25.5).astype(int).clip(0,3700)]
risk=sample('data/risk-mm.bin')
cars=sample('plans/vehicles-mm.bin')
hard=free&(risk>=290)&(cars>=390)
if __name__=='__main__':
 for k in [free,hard,phys&(risk>=290),free&(risk>=325)]:
  co,_=ndi.label(k);q=ends(6)[1];c=co[ij(q)]
  i,j=np.nonzero(co==c)
  print('06',len(i),xy(i.min(),j.min()),xy(i.max(),j.max()), '09',[co[ij(p)] for p in ends(9)])
  for p in [[-3.6,3.8],[-3.7,4.2],[-3.6,5.2],[-5.5,7.15]]:
   print(p,risk[ij(p)],co[ij(p)])
  if c:
   v=xy(i,j).T;print('farthest',v[np.argmax(np.linalg.norm(v-q,axis=1))])
