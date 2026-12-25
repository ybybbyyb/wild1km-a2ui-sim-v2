from dog10 import *
from vehicles9 import *
import time,collections
dt=.00125
def trial(rid,folder):
 st=time.time();sc,a,ids=world(rid,dt);cars=attach_cars(sc)
 xy=np.array(routes[int(rid)-1]['path_xy_m']);inv=np.argsort(ids);act=np.zeros(12);k=1;hit=[];stance=np.zeros(4,'i');log=[];times=[];forces=[];errors=[];jvals=[];link=[];controls=[];mot=[];bad=[];maxpen=0;status='timeout';worstTilt=0
 limbs=[l.name for l in a.links];feet=[x+'_calf' for x in ['FR','FL','RR','RL']]
 print('begin',rid,limbs,flush=True)
 for i in range(800*135):
  if i%16==0:
   M=a.root_pose.to_transformation_matrix();R=M[:3,:3];pos=M[:2,3].copy();yaw=math.atan2(R[1,0],R[0,0]);worstTilt=max(worstTilt,math.acos(np.clip(R[2,2],-1.,1.)))
   if R[2,2]<.65:status='fall';break
   d=xy[k]-pos;norm=np.linalg.norm(d)
   if norm<(.135 if k<len(xy)-1 else .115):
    hit.append([k,i,float(norm)])
    if k==len(xy)-1:status='arrived';break
    k+=1;d=xy[k]-pos;norm=np.linalg.norm(d)
   leg=xy[k]-xy[k-1];distance=np.linalg.norm(leg)
   normal=np.array([-leg[1],leg[0]])/distance
   cross=d@normal;direct=leg/distance;head=math.atan2(leg[1],leg[0])
   err=(head-yaw+math.pi)%(2*math.pi)-math.pi
   v=direct*np.clip(2.2*(d@direct),-.32,.8)+normal*np.clip(3.7*cross,-.42,.42)
   local=R[:2,:2].T@v
   cmd=np.array([np.clip(local[0],-.32,.8),np.clip(local[1],-.39,.39),np.clip(err*2.4-.19,-1.35,1.35)])
   if i<360:cmd[:]=0
   act=infer(a,ids,act,cmd);target=default+scale*act;controls.append(np.r_[i,k,cmd,act])
   if i%4000==0: print('progress',i,k,pos,norm,len(bad),flush=True)
  u=np.clip(20*(target-a.qpos[ids])-.55*a.qvel[ids],-23.5,23.5);a.set_qf(u[inv])
  vp,vq=motion((i+1)*dt)
  for j in range(1,6):cars[j].kinematic_target=Pose(vp[j],vq[j])
  sc.step()
  contact=np.zeros(4);sep=np.zeros(4)
  for ct in sc.get_contacts():
   if not ct.points:continue
   names=[b.entity.name for b in ct.bodies]
   foot=next((n for n,sh in zip(names,ct.shapes) if n in feet and isinstance(sh,px.PhysxCollisionShapeSphere)),None)
   for pt in ct.points:
    imp=np.linalg.norm(pt.impulse);penetration=max(-pt.separation,0.)
    if pt.separation>0 and imp<1e-7:continue
    if foot and 'deck' in names and abs(pt.normal[2])>.9:
     h=feet.index(foot);contact[h]+=imp;sep[h]=max(sep[h],penetration);maxpen=max(maxpen,penetration)
    else:bad.append([i,names,float(pt.separation),float(imp),pt.position.tolist()])
  stance+=(contact>1e-7)
  pr=a.root_pose
  log.append([*pr.p,*pr.q,*a.qpos[ids],*a.qvel[ids],*u,*contact,*sep])
  if i%8==0:
   link.append([l.entity.pose.to_transformation_matrix()[:3] for l in a.links])
   mot.append([c.entity.pose.to_transformation_matrix()[:3] for c in cars])
 L=np.float32(log);np.savez_compressed(folder/(rid+'.npz'),state=L,link=np.float32(link),vehicle=np.float32(mot),ctrl=np.float32(controls))
 segments=np.diff(xy,axis=0);delta=L[:,:2][:,None]-xy[:-1];proj=np.clip((delta*segments).sum(-1)/(segments**2).sum(1),0,1)
 xte=np.linalg.norm(delta-segments*proj[:,:,None],axis=2).min(1)
 lengths=np.linalg.norm(np.diff(L[:,:2],axis=0),axis=1)
 V=np.float32(mot);stroke=np.ptp(V[:,2,1,3]);turn=np.ptp(V[:,1,1,0])
 report=dict(name=rid,steps=len(L),seconds=len(L)*dt,dist=float(lengths.sum()),elapsed=time.time()-st,physx='SAPIEN '+s.__version__+' CPU PhysX',status=status,root='free',dt=dt,dof=a.dof,links=limbs,joints=order,vehicles=groups,touches=stance.tolist(),route=sha(routefile),policy=sha(rob/'policy.pt'),robot=sha(rob/'robot/go2.xml'),source=sha(p/'manifest.json'),grid=[sha(P(k+rid+'.npz')) for k in ['deck','site']],rig=sha(P('rig.json')),script=sha(P(__file__)),targetCount=len(xy)-1,hit=hit,goalError=float(np.linalg.norm(L[-1,:2]-xy[-1])),maxRollPitchDeg=math.degrees(worstTilt),maxTrack=float(xte.max()),avgTrack=float(xte.mean()),maxFootSolveDepthMM=1000*maxpen,badCount=len(bad),bad=bad[:30],trikeRangeY=float(stroke),craneRotationRangeDeg=float(np.ptp(np.rad2deg(np.arctan2(V[:,1,1,0],V[:,1,0,0])))))
 (folder/(rid+'.json')).write_text(json.dumps(report,indent=2))
 if bad:(folder/(rid+'_hits.json')).write_text(json.dumps(bad))
 print('end',rid,status,len(L),len(hit),len(bad),round(maxpen*1000,3),round(xte.max(),3),stance,stroke,turn,round(time.time()-st,2),bad[:1],flush=True)
if __name__=='__main__':
 dest=P(sys.argv[1]);dest.mkdir(exist_ok=True)
 for rid in sys.argv[2:]:
  assert not (dest/(rid+'.json')).exists()
  trial(rid,dest)
