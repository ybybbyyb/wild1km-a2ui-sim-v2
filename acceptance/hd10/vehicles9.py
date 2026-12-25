from site8 import *
direction=np.array([.233,.9725,0.]);direction/=np.linalg.norm(direction)
axis=np.array([direction[1],-direction[0],0])
wheels=['trike_frontWheel','trike_rearLeft','trike_rearRight']
center=np.array(veh['crane_upper']['pivot'])
top=[k for k in veh if any(s in k for s in ['_upper','_mast','_boom','_ropes','_tip'])]
def group(n):
 if n in wheels:return n
 if n.startswith('trike'):return 'trike'
 return 'slew' if n in top else 'crane'
groups=['crane','slew','trike']+wheels
def init():
 from scene import EmbreeScene,TriangleMesh
 a=np.load('east.npz');e=EmbreeScene();v=a['v'];t=a['t'].astype('i4');mesh=TriangleMesh(e,v,t)
 def ground(x):
  rays=np.float32(np.c_[x[:,:2],np.full(len(x),.32)])
  return .32-e.run(rays,np.tile(np.float32([0,0,-1]),(len(x),1)),query='DISTANCE')
 dz={};strokes=np.linspace(0,1.5,301);tab=[];checks={}
 for name,m in veh.items():
  ver=read(m)[0].astype(float);dz[name]=.024 if name.startswith('crane') else 0
  if name in wheels:
   offset=ver-m['pivot'];R=.258 if 'front' in name else .269
   lift=[]
   for d in strokes:
    w=offset@Rot.from_rotvec(axis*(-d/R)).as_matrix().T+(m['pivot']+d*direction);w=w[w[:,2]<-.08]
    lift.append((ground(w)-w[:,2]).max()+.00045)
   tab.append(lift);print(name,min(lift),max(lift),flush=True)
  elif ver[:,2].min()<.22:
   v0=ver[ver[:,2]<.22];gap=(v0[:,2]-ground(v0)).min()
   if 'foot' in name:dz[name]=float(-gap+.00045)
   checks[name]=[float(gap),float(gap+dz[name])]
 np.savez('wheel_grade.npz',s=strokes,z=np.array(tab))
 json.dump(dict(craneAdjustmentZ=dz,oldNewGroundGap=checks,pivot=center.tolist(),slewing=top,cycleSeconds=12,excursion=1.5,angleDeg=[-8,-1],wheelDirection=direction.tolist()),open('rig.json','w'),indent=2)
 print(checks)
if __name__=='__main__':init();sys.exit()
rig=json.load(open('rig.json'));dz=rig['craneAdjustmentZ']
tab=np.load('wheel_grade.npz');ss,zz=tab['s'],tab['z']
origins=np.array([[19.2,10,0],center,[20.45,-11.76,0]]+[veh[n]['pivot'] for n in wheels])
def motion(t):
 d=.75*(1-math.cos(t*math.pi/6));theta=math.radians(-4.5+3.5*math.cos(t*math.pi/6))
 q=np.zeros((6,4));q[:,0]=1;q[1,[0,3]]=[math.cos(theta/2),math.sin(theta/2)]
 pos=origins.copy();pos[2:]+=direction*d
 for i,r in enumerate([.258,.269,.269]):
  a=-d/(2*r);q[i+3,0]=math.cos(a);q[i+3,1:]=axis*math.sin(a);pos[i+3,2]+=np.interp(d,ss,zz[i])
 pos[2,2]+=np.mean(pos[3:,2]-origins[3:,2])
 return pos,q
def rigged(n):
 i=groups.index(group(n));V,T,C=read(veh[n]);return i,(V+[0,0,dz[n]]-origins[i]).astype('f'),T,C
def attach_cars(sc):
 import sapien as s
 px=s.physx;cars=[];material=px.PhysxMaterial(.7,.6,0)
 pos,q=motion(0)
 for i,k in enumerate(groups):
  ent=s.Entity();ent.name=k;body=px.PhysxRigidDynamicComponent();body.kinematic=True
  for n in veh:
   if group(n)!=k:continue
   _,v,t,c=rigged(n)
   # Convex parts capture stock meshes, split long boom and line sets into height sections.
   count=10 if 'ropes' in n else (4 if 'boom' in n or 'mast' in n else 1)
   z=v[:,2];ix=np.minimum(count-1,((z-z.min())*count/(np.ptp(z)+1e-6)).astype(int))
   for j in range(count):
    u=v[ix==j]
    if len(u)<8:continue
    shape=px.PhysxCollisionShapeConvexMesh(u,[1,1,1],material);shape.contact_offset=.001
    body.attach(shape)
  ent.add_component(body);ent.pose=s.Pose(pos[i],q[i]);sc.add_entity(ent);cars.append(body)
 return cars

