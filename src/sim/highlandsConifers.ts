import * as T from 'three';
import type { ObstacleInstance } from './types';

// ENU trees share their transform and row identifier with the physics loader.
// The long boughs remain present all the way to the horizon. Only sub-branches
// fade, so there is no mesh/card switch or transparent sorting dependency.
const V = T.Vector3;
const tau = Math.PI * 2;
function template(prototype: number, seed: number) {
  const rand = () => ((seed = (Math.imul(seed, 1664525) + 1013904223) >>> 0) / 4294967296);
  const h = prototype === 4 ? 8.6 : 7.6;
  const width = prototype === 3 ? 1.94 : prototype === 4 ? 1.58 : 2.16;
  const start = prototype === 5 ? .31 : .24;
  const layers = prototype === 4 ? 16 : 13;
  const green = prototype === 3 ? new V(.23,.36,.21) :
    prototype === 4 ? new V(.18,.31,.245) : new V(.29,.38,.19);
  const bark = new V(.39,.285,.205);
  function buffer() {
    const pos:number[] = [], colors:number[] = [], origin:number[] = [], uv:number[] = [], indices:number[] = [];
    return {
      vertex(p:T.Vector3, base:T.Vector3, rgb:T.Vector3, light:number, s=0, t=0) {
        uv.push(s,t);
        pos.push(p.x,p.y,p.z);
        origin.push(base.x,base.y,base.z);
        colors.push(rgb.x*light,rgb.y*light,rgb.z*light);
        return pos.length / 3 - 1;
      },
      tri(a:number,b:number,c:number) { indices.push(a,b,c); },
      finish() {
        const g = new T.BufferGeometry();
        g.setAttribute('uv',new T.Float32BufferAttribute(uv,2));
        g.setAttribute('position',new T.Float32BufferAttribute(pos,3));
        g.setAttribute('pivot',new T.Float32BufferAttribute(origin,3));
        g.setAttribute('tint',new T.Float32BufferAttribute(colors,3));
        g.setIndex(indices);
        return g;
      }
    };
  }
  const core = buffer(), detail = buffer();
  let prev = -12;
  for (const [y,r] of [[-.36,.22],[.1,.22],[.76,.193],[h*.46,.137],[h*.76,.072],[h,.012]]) {
    const first = prev + 12;
    for (let j=0;j<12;j++) {
      const a=j*tau/12;
      const p = new V(Math.cos(a)*r,y,Math.sin(a)*r);
      const i=core.vertex(p,p,bark,.94+.13*Math.cos(7*a));
      const k=(j+1)%12;
      if(prev>=0) {
        core.tri(prev+j,i,first+k);
        core.tri(prev+j,first+k,prev+k);
      }
    }
    prev=first;
  }
  // Fold each spray down along both edges; subsidiary shoots grow from the spine.
  function spray(dst:ReturnType<typeof buffer>,base:T.Vector3,end:T.Vector3,w:number,lit:number) {
    const d=end.clone().sub(base);
    const side=new V(-d.z,0,d.x).normalize();
    const mid=base.clone().lerp(end,.49);
    mid.y-=.13*w;
    const a=dst.vertex(base,base,green,lit*.61,0,0);
    const b=dst.vertex(mid,base,green,lit*1.08,.5,0);
    const c=dst.vertex(end,base,green,lit*1.26,1,0);
    for (const sign of [-1,1]) {
      const edge=mid.clone().addScaledVector(side,w*sign);
      edge.y-=w*(.24+.6*rand());
      const e=dst.vertex(edge,dst===core?mid:base,green,lit*(.71+.28*rand()),.5,sign);
      dst.tri(a,b,e);dst.tri(e,b,c);
    }
  }
  for (let i=0;i<layers;i++) {
    const u=i/layers, count=5+Math.floor(rand()*3);
    const az=rand()*tau;
    for(let j=0;j<count;j++) {
      const a=az+(j+.32*rand())*tau/count;
      const axis=new V(Math.cos(a),0,Math.sin(a)), side=new V(-axis.z,0,axis.x);
      const f=start+(.997-start)*(i+.91*rand())/layers;
      const from=new V(0,h*f,0);
      const len=width*(.7+.42*rand())*(.09+.93*(1-u)**.74);
      const to=from.clone().addScaledVector(axis,len);
      to.y+=len*(.24*u-.26+.32*rand());
      const light=(.81+.34*u)*(.76+.43*rand());
      const w=len*(.085+.048*rand());
      spray(core,from,to,w,light);
      for(let k=0;k<13;k++) {
        const s=(k+.6*rand())/14, sign=k%2?1:-1;
        const p=from.clone().lerp(to,s);p.y-=Math.sin(s*Math.PI)*w*.12;
        const l=len*(.34-.19*s)*(.68+.54*rand());
        const tip=p.clone().addScaledVector(axis,.74*l).addScaledVector(side,l*sign);
        tip.y+=l*(rand()*.76-.52);
        spray(detail,p,tip,l*.222,light*(.88+.34*rand()));
        for(let m=0;m<7;m++){
          const q=p.clone().lerp(tip,.08+.13*m);
          const needle=q.clone().addScaledVector(axis,l*(m%2?.39:-.17))
            .addScaledVector(side,sign*l*(.13+.27*rand()));
          needle.y+=l*(.62*rand()-.29);
          spray(detail,q,needle,l*.074,light*(.89+.48*rand()));
        }
      }
    }
  }
  spray(core,new V(0,h-.85,0),new V(.02,h+.08,.025),.18,1.25);
  return [core.finish(),detail.finish()];
}

type TreeRow=Pick<ObstacleInstance,'kind'|'forestId'|'treePrototype'|'x'|'y'|'z'|'yaw'|'scale'> &
  {crownScale?:number,stemScale?:number};
export function addHighlandsConifers(group:T.Group, obstacles:TreeRow[], audit:{value:number}, dense=false) {
  const trees=obstacles.filter(o=>o.kind==='trees');
  const detailBatches:{mesh:T.InstancedMesh, base:T.InstancedMesh, rows:TreeRow[]}[]=[];
  const materials=[false,true].map(detail=>new T.ShaderMaterial({
    uniforms:{audit},side:T.DoubleSide,depthWrite:true,
    defines:{...(detail?{SHOOTS:1}:{}),...(dense?{FOREST:1}:{})},
    vertexShader:`
      attribute vec3 tint,pivot;
      attribute float treeId;
      #ifdef FOREST
      attribute float stemScale;
      #endif
      varying vec3 world,albedo;
      varying float id;
      varying vec2 coord;
      void main(){
        coord=uv;
        vec3 p=position;
        float d=distance(cameraPosition,instanceMatrix[3].xyz);
        #ifdef SHOOTS
          p=mix(p,pivot,smoothstep(35.,87.,d));
        #else
          // Increase projected bough width as the individual shoots become subpixel.
          if(abs(uv.y)>.5) p+=(p-pivot)*vec3(1.45,2.15,1.45)*smoothstep(33.,92.,d);
        #endif
        #ifdef FOREST
          // Separate radial scales keep a wide crown from widening a narrow trunk.
          if(tint.r>tint.g) {
            p.xz*=stemScale;
            if(p.y<0.)p.y=min(p.y,-.22/instanceMatrix[1].y);
          } else {
            float h=instanceMatrix[1].y;
            float crownFloor=min(1.15/h,4.5);
            p.y+=max(0.,crownFloor-1.4)*clamp((7.6-p.y)/6.2,0.,1.);
          }
        #endif
        world=(modelMatrix*instanceMatrix*vec4(p,1.)).xyz;
        id=treeId;
        float r=fract(id*.618034);
        albedo=tint*(.87+.24*r)*vec3(.94+.18*r,1.,1.12-.22*r);
        gl_Position=projectionMatrix*viewMatrix*vec4(world,1.);
      }`,
    fragmentShader:`
      uniform float audit;
      varying vec3 world,albedo;
      varying float id;
      varying vec2 coord;
      void main(){
        float lateral=abs(coord.y);
        float along=coord.x-.24*lateral;
        float grain=along*15.+sin(along*26.+id)*.48;
        float cut=1.-smoothstep(.04,.23,fwidth(along));
        float strand=fract(grain);
        float d=distance(cameraPosition,world)/(1.+.012*max(0.,cameraPosition.y-60.));
        float sharp=cut*(1.-smoothstep(15.,56.,d));
        float gap=.17+.81*strand;
        if(lateral>mix(1.,gap,sharp))discard;
        if(audit>.5){gl_FragColor=vec4(mod(floor(id+.5),256.),floor((id+.5)/256.),3.,255.)/255.;return;}
        vec3 n=normalize(cross(dFdx(world),dFdy(world)));
        float sun=dot(n,normalize(vec3(.65,.78,.38)));
        vec3 c=albedo*(.82+.46*max(sun,0.)+.12*max(-sun,0.)) + vec3(.021,.029,.045);
        if(albedo.r>albedo.g) {
          float a=world.x*132.+world.z*61.+sin(world.y*4.+world.z*9.);
          a+=2.2*sin(4.*a+world.y*24.)+cos(world.y*17.-a*.3);
          c*=.91+.12*sin(a)+.09*sin(3.7*a+world.y);
        }
        c*=1.+sharp*(strand-.5)*.34*step(.01,lateral);
        gl_FragColor=vec4(mix(c,vec3(.827,.873,.91),1.-exp(-.00195*d-.000003*d*d)),1.);
      }`
  }));
  const obj=new T.Object3D();
  for(const prototype of [3,4,5]) for(let variant=0;variant<3;variant++){
    const rows=trees.filter(o=>o.treePrototype===prototype && (o.forestId! % 3)===variant);
    if(!rows.length)continue;
    const pair=template(prototype,prototype*2971+43*variant).map((g,i)=>{
      const m=new T.InstancedMesh(g,materials[i],rows.length);
      m.name='Highlands '+prototype+' / '+variant+(i?' shoots':' trunk and boughs');
      const ids=new T.InstancedBufferAttribute(new Float32Array(rows.length),1);
      g.setAttribute('treeId',ids);
      if(dense){
        g.setAttribute('stemScale',new T.InstancedBufferAttribute(Float32Array.from(rows,o=>o.stemScale!),1));
        m.frustumCulled=false;
      }
      if(!i)rows.forEach((o,k)=>{
        obj.position.set(o.x,o.z,-o.y);obj.rotation.y=o.yaw;obj.scale.set(o.crownScale??o.scale,o.scale,o.crownScale??o.scale);obj.updateMatrix();
        m.setMatrixAt(k,obj.matrix);ids.setX(k,o.forestId!);
      });
      else {m.count=0;m.frustumCulled=false;m.instanceMatrix.setUsage(T.DynamicDrawUsage)}
      group.add(m);
      return m;
    });
    detailBatches.push({mesh:pair[1],base:pair[0],rows});
  }
  const matrix=new T.Matrix4(), clip=new T.Matrix4(), frustum=new T.Frustum(), sphere=new T.Sphere();
  return {
    materials,
    update(camera:T.Camera){
      camera.updateMatrixWorld();
      frustum.setFromProjectionMatrix(clip.multiplyMatrices(camera.projectionMatrix,camera.matrixWorldInverse));
      for(const {mesh,base,rows} of detailBatches){
        const ids=mesh.geometry.getAttribute('treeId');
        mesh.count=0;
        rows.forEach((o,i)=>{
          const p=camera.position;
          if((p.x-o.x)**2+(p.y-o.z)**2+(p.z+o.y)**2>=87**2)return;
          sphere.center.set(o.x,o.z+4.3*o.scale,-o.y);sphere.radius=5.5*o.scale+(dense?3.4*o.crownScale!:0);
          if(!frustum.intersectsSphere(sphere))return;
          base.getMatrixAt(i,matrix);mesh.setMatrixAt(mesh.count,matrix);if(dense)mesh.geometry.getAttribute('stemScale').setX(mesh.count,o.stemScale!);
          ids.setX(mesh.count++,o.forestId!);
        });
        if(dense)mesh.geometry.getAttribute('stemScale').needsUpdate=true;
        ids.needsUpdate=true;mesh.instanceMatrix.needsUpdate=true;
      }
    }
  };
}
