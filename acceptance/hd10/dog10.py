from site8 import *
import sapien as s
import torch
import xml.etree.ElementTree as ET
torch.set_num_threads(1)
px=s.physx;Pose=s.Pose
def vec(el,key,default='0 0 0'):return np.fromstring(el.get(key,default),sep=' ')
def pose(el):
 q=vec(el,'quat','1 0 0 0');return Pose(vec(el,'pos'),q/np.linalg.norm(q))
def quat(a,k=2):
 q=np.zeros(4);q[0]=math.cos(a/2);q[k+1]=math.sin(a/2);return q
order=[leg+'_'+j for leg in ('FR','FL','RR','RL') for j in ('hip','thigh','calf')]
def dog(sc,start):
 xml=ET.parse(rob/'robot/go2.xml')
 ab=sc.create_articulation_builder()
 mat=px.PhysxMaterial(.88,.8,0)
 def build(el,parent=None):
  l=ab.create_link_builder(parent);name=el.get('name');l.set_name(name)
  if parent:
   j=el.find('joint');cls=j.get('class')
   frame=quat(0 if cls=='abduction' else np.pi/2)
   limits=vec(xml.find(".//default[@class='%s']/joint"%cls),'range')
   l.set_joint_name(name);l.set_joint_properties('revolute',[limits],Pose(vec(el,'pos'),frame),Pose(q=frame),0,0)
  im=el.find('inertial');l.set_mass_and_inertia(float(im.get('mass')),pose(im),vec(im,'diaginertia'))
  for g in el.findall('geom'):
   c=g.get('class')
   if c=='visual':continue
   if c=='foot':l.add_sphere_collision(Pose([-.002,0,-.213]),.0248,material=mat);continue
   dims=vec(g,'size')
   if g.get('type')=='box':l.add_box_collision(pose(g),dims,material=mat)
   elif g.get('type')=='cylinder':l.add_cylinder_collision(pose(g)*Pose(q=quat(-np.pi/2,1)),*dims,material=mat)
   else:l.add_sphere_collision(pose(g),dims[0],material=mat)
  for kid in el.findall('body'):build(kid,l)
 build(xml.find('worldbody/body'))
 ab.set_initial_pose(start)
 art=ab.build(fix_root_link=False)
 art.set_solver_position_iterations(12);art.set_solver_velocity_iterations(4)
 names=[j.name for j in art.active_joints];ids=np.array([names.index(n) for n in order])
 for j in art.active_joints:j.set_armature([.01])
 for l in art.links:
  for shape in l.collision_shapes:shape.contact_offset=.006
 art.set_qpos(np.tile([0.,.8,-1.5],4)[np.argsort(ids)])
 return art,ids
def world(rid,dt=.0025):
 sc=s.Scene([px.PhysxCpuSystem()]); sc.set_timestep(dt)
 for k in ['deck','site']:
  ar=np.load(k+rid+'.npz');e=s.Entity();e.name=k;body=px.PhysxRigidStaticComponent()
  sh=px.PhysxCollisionShapeTriangleMesh(ar['v'],ar['t'],[1,1,1],px.PhysxMaterial(.9,.83,0));sh.contact_offset=.002
  body.attach(sh);e.add_component(body);sc.add_entity(e)
 r=routes[int(rid)-1];xy=r['start_xyz'][:2];yaw=r['initial_yaw_rad']
 hit=sc.physx_system.raycast([*xy,1.],[0.,0.,-1.],2.)
 print('terrain',hit.position,flush=True)
 start=Pose([*xy,hit.position[2]+.353],quat(yaw))
 return sc,*dog(sc,start)
policy=torch.jit.load(str(rob/'policy.pt'),map_location='cpu').eval()
default=np.tile([0.,.8,-1.5],4);scale=np.tile([.125,.25,.25],4)
def infer(a,ids,action,cmd):
 R=a.root_pose.to_transformation_matrix()[:3,:3]
 obs=np.concatenate([.25*(R.T@a.root_angular_velocity),-R[2],cmd,a.qpos[ids]-default,.05*a.qvel[ids],action])
 with torch.inference_mode():return policy(torch.tensor(obs,dtype=torch.float32).reshape(1,-1)).numpy()[0]
if __name__=='__main__':
 sc,a,ids=world('04');print(a.dof,ids,a.root_pose,[l.name for l in a.links]);act=np.zeros(12);cmd=np.array([.55,0.,0.])
 for i in range(2000):
  if i%8==0:act=infer(a,ids,act,cmd if i>=200 else np.zeros(3));target=default+act*scale
  a.set_qf(np.clip(20*(target-a.qpos[ids])-.55*a.qvel[ids],-23.5,23.5)[np.argsort(ids)])
  sc.step()
  if i%200==0:print(i,a.root_pose,[(x.bodies[0].entity.name,x.bodies[1].entity.name,round(x.points[0].separation,5)) for x in sc.get_contacts() if x.points])

