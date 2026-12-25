import * as T from 'three';

// The imported model batches both fences and some gate hardware into shared meshes.
// Clip only the front strip, in station coordinates, preserving normals and UVs.
function clearOpening(mesh:T.Mesh) {
  const g=mesh.geometry as T.BufferGeometry;
  g.computeBoundingBox();
  const b=g.boundingBox!.clone().applyMatrix4(mesh.matrixWorld);
  if(b.min.x>=3.28||b.max.x<=-3.28||b.max.z<30.6||b.min.z>31.85||b.min.y>3.2||b.max.y<.15)return;
  const attrs=Object.entries(g.attributes);
  const pos=g.getAttribute('position');
  const points=Array.from({length:pos.count},(_,i)=>new T.Vector3().fromBufferAttribute(pos,i).applyMatrix4(mesh.matrixWorld));
  const indices:number[]=[];
  const extra=attrs.map(()=>[] as number[]);
  let added=0,changed=false;
  function edge(i:number,j:number,x:number) {
    const f=(x-points[i].x)/(points[j].x-points[i].x);
    attrs.forEach(([,a],k)=>{
      for(let dim=0;dim<a.itemSize;dim++)extra[k].push(T.MathUtils.lerp(a.getComponent(i,dim),a.getComponent(j,dim),f));
    });
    return pos.count+added++;
  }
  for(let k=0;k<(g.index?.count??pos.count);k+=3){
    const tri=[k,k+1,k+2].map(i=>g.index?.getX(i)??i);
    const pts=tri.map(i=>points[i]);
    if(!pts.every(p=>p.z>30.6&&p.z<31.85&&p.y<3.2)||pts.every(p=>p.x>=3.28)||pts.every(p=>p.x<=-3.28)){
      indices.push(...tri);continue;
    }
    changed=true;
    for(const sign of [-1,1]){
      const poly:number[]=[];
      for(let n=0;n<3;n++){
        const i=tri[n],j=tri[(n+1)%3],inside=points[i].x*sign>=3.28;
        if(inside)poly.push(i);
        if(inside!==(points[j].x*sign>=3.28))poly.push(edge(i,j,sign*3.28));
      }
      for(let n=2;n<poly.length;n++)indices.push(poly[0],poly[n-1],poly[n]);
    }
  }
  if(!changed)return;
  const next=new T.BufferGeometry();
  attrs.forEach(([name,a],k)=>{
    const values=new Float32Array(a.count*a.itemSize+extra[k].length);
    for(let i=0;i<a.count;i++)for(let dim=0;dim<a.itemSize;dim++)values[i*a.itemSize+dim]=a.getComponent(i,dim);
    values.set(extra[k],a.count*a.itemSize);
    next.setAttribute(name,new T.BufferAttribute(values,a.itemSize));
  });
  next.setIndex(indices);
  mesh.geometry=next;
  g.dispose();
}

export function fitStationGate(scene:T.Group,open:boolean) {
  scene.updateMatrixWorld(true);
  scene.traverse(o=>{if((o as T.Mesh).isMesh)clearOpening(o as T.Mesh)});
  const steel=new T.MeshStandardMaterial({color:0x465960,roughness:.54,metalness:.52});
  const zinc=new T.MeshStandardMaterial({color:0x9ba5a1,roughness:.64,metalness:.47});
  const yellow=new T.MeshStandardMaterial({color:0xf7b420,roughness:.69});
  const black=new T.MeshStandardMaterial({color:0x212825,roughness:.68});
  const cube=new T.BoxGeometry();
  for(const sign of [-1,1]){
    const hinge=new T.Group();
    hinge.name=sign<0?'GateLeaf_Left':'GateLeaf_Right';
    hinge.position.set(sign*3.28,0,31.21);
    hinge.rotation.y=open?sign*Math.PI/2:0;
    scene.add(hinge);
    function bar(x:number,y:number,z:number,w:number,h:number,d:number,mat:T.Material,tilt=0){
      const obj=new T.Mesh(cube,mat);
      obj.position.set(-sign*x,y,z);
      obj.scale.set(w,h,d);
      obj.rotation.z=-sign*tilt;
      hinge.add(obj);
    }
    for(const h of [.19,.82,2.48])bar(1.6375,h,0,3.275,.115,.13,steel);
    for(let j=1;j<=23;j++)bar(j*3.275/24,1.33,0,.037,2.23,.046,zinc);
    for(const x of [.06,3.215])bar(x,1.34,0,.12,2.39,.14,steel);
    bar(1.6375,1.33,-.078,3.78,.072,.038,steel,.625);
    for(const y of [.48,2.17])bar(.04,y,.02,.08,.29,.18,zinc);
    bar(3.13,.81,.084,.30,.21,.052,zinc);
    bar(1.64,1.55,.055,.52,.38,.036,black);
    bar(1.64,1.55,.079,.48,.34,.018,yellow);
    bar(1.64,1.61,.095,.046,.16,.012,black);
    bar(1.64,1.44,.095,.046,.045,.012,black);
  }
  scene.updateMatrixWorld(true);
}
