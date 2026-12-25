from pathlib import Path as P
import hashlib,csv,json,sys
import numpy as np
base=P(__file__).resolve().parent
hd=base/'public/assets/kosmo-hd9'
evidence=base/'acceptance/hd10'
run=evidence/'hd10_20261223_1602'
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def read(p):return json.loads(p.read_bytes())
assert sha(hd/'manifest.json')=='2b5d98e77700a975c45f06043dfacd72af7e9e2462f5b2d8747deb2c99ba9b80'
assert sha(hd/'trajectory.json')=='fce39b852ec140c29928c4b055219645ae08f166e5655d142582afb16fa3e430'
m=read(hd/'manifest.json')
assert len(m['chunks'])==279 and sum(c['triangles'] for c in m['chunks'])==27612918
for c in m['chunks']:
 assert sha(hd/c['file'])==c['sha256'],c['file']
rows=list(csv.DictReader(open(evidence/'routes.csv')))
routes=read(hd/'trajectory.json')['routes']
assert len(rows)==len(routes)==12 and not read(run/'vehicle.json')['hits']
for route,row in zip(routes,rows):
 k=row['route']
 assert route['route_id']=='K1124-'+k
 report=read(run/(k+'.json'))
 assert report['route']==sha(hd/'trajectory.json') and report['script']==sha(evidence/'patrol11.py')
 assert report['status']=='arrived' and report['badCount']==0 and report['dof']==12 and report['root']=='free'
 assert not read(run/(k+'_visual.json'))['hits']
 f=run/(k+'.npz')
 assert sha(f)==row['sha256']
 with np.load(f) as data:
  s,L,V,ctrl=[data[n] for n in ['state','link','vehicle','ctrl']]
  assert len(s)==len(L)*8==len(V)*8==len(ctrl)*16==int(row['steps'])
  assert np.isfinite(s).all() and np.ptp(s[:,7:19],axis=0).min()>.05 and np.max(s[:,47:51])<.00015
  assert np.ptp(V[:,2,1,3])>1.45 and np.ptp(V[:,1,1,0])>.12
  ref=np.array(route['path_xy_m'])
  assert [p[0] for p in report['hit']]==list(range(1,len(ref)))
  dist=np.linalg.norm(s[[0]+[p[1]-1 for p in report['hit']],:2]-ref,axis=1)
  assert dist[0]<1e-4 and dist.max()<.13501 and dist[-1]<.11501
print('HD10 verified: 279 chunks, 12 routes,',sum(int(row['steps']) for row in rows),'PhysX steps')
