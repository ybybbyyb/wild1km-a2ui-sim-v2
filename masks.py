import numpy as np,json
from pathlib import Path
from scipy import ndimage as ndi
from scipy.spatial import cKDTree
import math
s=Path('public/assets/indoor-scans/indoor_kosmo1124')
def load(k):return json.loads(Path(k).read_text())
routes=load(s/'trajectory.json')['routes']
def mask(k,dt='u1'):return np.fromfile(k,dt).reshape(1571,1451)
z=mask(s/'trench_candidate/ground-v4-mm.bin','i2')
edge,eq,proxy,body,base,valid=[mask('../grid/'+k+'.bin') for k in ['edge','margin','proxy','body','before','valid']]
support=(z>=-480)&(z<=350)&(edge>=36)
equip=eq>=33
phys=support&equip&~proxy.astype(bool)
free=phys&(valid>0)
def ij(p):return int(np.floor((p[1]+41.5)*20+.5)),int(np.floor((p[0]+37.5)*20+.5))
def xy(i,j):return np.array([j*.05-37.5,i*.05-41.5])
def ends(n):return [routes[n-1][k+'_xyz'][:2]for k in ['start','goal']]
def near(p,m):
 i,j=ij(p);u,v=np.nonzero(m)
 if not len(u):return None
 k=np.argmin((u-i)**2+(v-j)**2)
 return xy(u[k],v[k]).round(3).tolist()
if __name__=='__main__':
 ns=[3,4,5,6,9]
 for n in ns:
  print(n,[(p,*(int(a[ij(p)])for a in [z,edge,eq,proxy,body,base,valid]),near(p,free))for p in ends(n)])
 out={}
 for name,mask0 in [('ground',support),('equipment',equip),('supportEq',support&equip),('noEq',support&(proxy==0)),('physical',phys),('oldValid',phys&(base>0)),('r12',free),('10cm',free[::2,::2])]:
  a,count=ndi.label(mask0);data={}
  for n in ns:
   p,q=ends(n)
   def ind(p):return ij(p) if name!='10cm' else tuple(int(np.floor((v+d)*10+.5)) for v,d in zip(p[::-1],[41.5,37.5]))
   x,y=int(a[ind(p)]),int(a[ind(q)])
   data[n]=[x,y]
   if name in ('physical','r12') and x*y and x!=y:
    data[n].extend([near(q,a==x),near(p,a==y)])
  out[name]=data;print(name,data)
 Path('../grid/groups.json').write_text(json.dumps(out,indent=2))
