from vehicles9 import *
import fcl
def obj(v,t):
 m=fcl.BVHModel();m.beginModel(len(t),len(v));m.addSubModel(v,t);m.endModel();return fcl.CollisionObject(m)
dog=np.load('dogfull.npz');parts=[]
for j in range(13):
 vs=[];ts=[];offset=0
 for i in range(len(dog.files)//4):
  if int(dog[f'{i}j'])!=j:continue
  v,t=dog[f'{i}v'],dog[f'{i}t']
  vs.append(v);ts.append(t+offset);offset+=len(v)
 v=np.vstack(vs);t=np.vstack(ts);parts.append(obj(v,t))
 if j==9:
  w=v[v[:,2]<-.214];print('foot radius',np.linalg.norm(w-[-.002,0,-.213],axis=1).max())
cars=[];corners=[]
for n in veh:
 i,v,t,c=rigged(n);cars.append((n,i,obj(v,t)))
 import itertools
 corners.append(np.array(list(itertools.product(*zip(v.min(0),v.max(0)))))) 
dest=P(sys.argv[1])
for rid in sys.argv[2:]:
 a=np.load(dest/(rid+'.npz'));L=a['link'];hits={};count=0
 maps={}
 for k in ['site','deck']:
  d=np.load(k+rid+'.npz');maps[k]=obj(d['v'],d['t'])
 V=a['vehicle'];narrow=0;smallest=1e6
 for (name,i,car),corn in zip(cars,corners):
  points=corn@V[:,i,:,:3].transpose(0,2,1)+V[:,i,None,:,3]
  low=points.min(1);hi=points.max(1)
  delta=np.maximum(0,np.maximum(low-L[:,0,:,3],L[:,0,:,3]-hi))
  near=np.linalg.norm(delta,axis=1)
  smallest=min(smallest,float(near.min()))
  for h in np.flatnonzero(near<.98):
   car.setTransform(fcl.Transform(V[h,i,:,:3].astype(float),V[h,i,:,3].astype(float)))
   for j,T in enumerate(L[h]):
    part=parts[j];part.setTransform(fcl.Transform(T[:,:3].astype(float),T[:,3].astype(float)))
    narrow+=1;res=fcl.CollisionResult()
    if fcl.collide(part,car,fcl.CollisionRequest(num_max_contacts=1,enable_contact=True),res):
     hits.setdefault(name+str(j),[]).append([int(h),*res.contacts[0].pos.tolist()])
 for h,frame in enumerate(L):
  for j,T in enumerate(frame):
   part=parts[j];part.setTransform(fcl.Transform(T[:,:3].astype(float),T[:,3].astype(float)))
   for name,surf in maps.items():
    res=fcl.CollisionResult();count+=1
    if fcl.collide(part,surf,fcl.CollisionRequest(num_max_contacts=1,enable_contact=True),res):
     pt=res.contacts[0].pos
     hits.setdefault(name+str(j),[]).append([h,*pt.tolist()])
 print(rid,count,{k:len(v) for k,v in hits.items()},flush=True)
 json.dump(dict(query=count,vehFrames=len(V),vehNarrow=narrow,vehRootBoxDistance=smallest,hits=hits),open(dest/(rid+'_visual.json'),'w'))
