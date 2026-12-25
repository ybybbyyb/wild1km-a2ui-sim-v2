from pathlib import Path as P
import hashlib,json,numpy as np,struct,math,sys,os
from scipy.spatial.transform import Rotation as Rot
from scipy.spatial import cKDTree
home=P('../repair_all12_park7')
p=home/'park7'
rob=P.home()/'bend_20261204_rsi/dynamics'
sha=lambda f:hashlib.sha256(f.read_bytes()).hexdigest()
routefile=home/'trajectory.frozen.json'
assert sha(routefile)=='fce39b852ec140c29928c4b055219645ae08f166e5655d142582afb16fa3e430'
assert sha(p/'manifest.json')=='488bc70f5cfa92be123dbf2c20302a12a5c59ca28c78313092ef8186297578e1'
routes=json.load(open(routefile))['routes']
man=json.load(open(p/'manifest.json')); veh=man['vehicles']['parts']
def read(m):
 f=p/m['file'];assert sha(f)==m['sha256']
 b=f.read_bytes();nv,ni=struct.unpack_from('<II',b)
 return np.frombuffer(b,'<f4',3*nv,8).reshape(-1,3),np.frombuffer(b,'<u4',ni,8+16*nv).reshape(-1,3),np.frombuffer(b,'u1',nv*4,8+nv*12).reshape(-1,4)[:,:3]
def cut(v,t):
 u,ix=np.unique(t.ravel(),return_inverse=True);return v[u],ix.reshape(-1,3).astype('u4')
if __name__=='__main__':
 V=[];T=[];idx=[];n=0
 for i,m in enumerate(man['chunks']):
  if m['name'] in veh or m['lo'][2]>1.12 or m['hi'][2]<-.65:continue
  v,t,c=read(m)
  if m['file']=='aprons.bin':
   # Exposed top triangles only on the contiguous pavement. Keep plinths intact.
   t=np.vstack((t[:-24].reshape(-1,12,3)[:,2:4].reshape(-1,3),t[-24:]))
  z=v[:,2][t];keep=(z.max(1)>=-.65)&(z.min(1)<=1.12)
  if not keep.any():continue
  v,t=cut(v,t[keep]);V.append(v);T.append(t+n);n+=len(v);idx.append(np.full(len(t),i,'u2'))
 v=np.vstack(V);t=np.vstack(T);idx=np.concatenate(idx)
 lo=np.empty((len(t),2),'f');hi=lo.copy()
 for a in [0,1]:
  x=v[:,a][t];lo[:,a]=x.min(1);hi[:,a]=x.max(1)
 centers=(hi+lo)*.5;bounds=np.linalg.norm(hi-lo,axis=1)*.5
 for r in routes:
  rid=r['route_id'][-2:];xy=np.array(r['path_xy_m']);line=np.vstack([np.linspace(a,b,max(2,int(np.linalg.norm(b-a)*10)+2)) for a,b in zip(xy,xy[1:])])
  a=xy.min(0)-1.55;b=xy.max(0)+1.55
  sel=np.flatnonzero((lo[:,0]<=b[0])&(lo[:,1]<=b[1])&(hi[:,0]>=a[0])&(hi[:,1]>=a[1]))
  d=cKDTree(line).query(centers[sel],workers=3)[0]
  use=sel[d<bounds[sel]+1.5];ap=idx[use]==len(man['chunks'])-1
  print(rid,len(use),ap.sum(),xy[0],xy[-1],flush=True)
  for k,mask in [('deck',ap),('site',~ap)]:
   W,U=cut(v,t[use[mask]]);np.savez(f'{k}{rid}.npz',v=W,t=U)
 a=(lo[:,0]<24)&(hi[:,0]>15)&(lo[:,1]<17)&(hi[:,1]>-14)
 W,U=cut(v,t[a]);np.savez('east.npz',v=W,t=U)
