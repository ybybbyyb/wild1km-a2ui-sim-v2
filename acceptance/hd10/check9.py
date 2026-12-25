from vehicles9 import *
import fcl
def obj(v,t):
 m=fcl.BVHModel();m.beginModel(len(t),len(v));m.addSubModel(v,t);m.endModel();return fcl.CollisionObject(m)
models={};box={}
for name in veh:
 i,v,t,c=rigged(name);models[name]=obj(v,t)
 box[name]=np.array([v.min(0),v.max(0)])
B={n:[] for n in veh}
for it in range(61):
 pos,q=motion(it*.2)
 for n in veh:
  i=groups.index(group(n));R=Rot.from_quat(np.roll(q[i],-1)).as_matrix();F=box[n];a,b=R@F.mean(0)+pos[i],abs(R)@(F[1]-F[0])*.5;B[n].append([a-b,a+b])
B={n:(np.min(v,axis=(0,1))-.015,np.max(v,axis=(0,1))+.015) for n,v in B.items()}
objects=[]
for i,m in enumerate(man['chunks']):
 if m['name'] in veh:continue
 names=[n for n,(lo,hi) in B.items() if np.all(m['hi']>=lo) and np.all(m['lo']<=hi)]
 if not names:continue
 v,t,c=read(m);sel=np.zeros(len(t),bool)
 lo=np.stack([v[:,j][t].min(1) for j in range(3)],1);hi=np.stack([v[:,j][t].max(1) for j in range(3)],1)
 near=[]
 for n in names:
  x,y=B[n];u=(hi[:,0]>x[0])&(lo[:,0]<y[0])&(hi[:,1]>x[1])&(lo[:,1]<y[1])&(hi[:,2]>x[2])&(lo[:,2]<y[2])
  if u.any():sel|=u;near.append(n)
 if sel.any():
  w,h=cut(v,t[sel]);objects.append((obj(w,h),near,i));print('mesh',i,m['name'],len(h),flush=True)
hits={};frames=int(sys.argv[1]);tests=0
for it in range(frames+1):
 pos,q=motion(it*12/frames)
 for name,o in models.items():
  i=groups.index(group(name));o.setTransform(fcl.Transform(q[i],pos[i]))
 for static,names,i in objects:
  for n in names:
   if group(n)=='crane' and it>0:continue
   tests+=1;res=fcl.CollisionResult()
   if fcl.collide(models[n],static,fcl.CollisionRequest(num_max_contacts=1,enable_contact=True),res):
    key=f'{i}_{n}';hits.setdefault(key,[]).append([it,res.contacts[0].pos.tolist()])
 if it%30==0:print('frame',it,[(n,len(a),np.round(a[0][1],2).tolist()) for n,a in hits.items()],flush=True)
json.dump(dict(frames=frames+1,tests=tests,hits=hits),open(sys.argv[2],'w'))
