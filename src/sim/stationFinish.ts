import * as T from 'three';

type FinishState = 'off' | 'loading' | 'active' | 'unavailable';

// Optional visual layer only. The original UVs, normal maps, weathering and colliders stay intact.
export function stationFinish() {
  const specs = [
    { name: 'WX · Formwork', file: '01_concrete_wall.jpeg', weight: 0.32, scale: 'vec2(1.8, 1.8)' },
    { name: 'WX · tank', file: '03_transformer_paint.jpeg', weight: 0.25, scale: 'vec2(1.15, 1.15)' },
  ];
  let yard: T.Group | undefined;
  let wanted = false, started = false, dead = false;
  let state: FinishState = 'off';
  const maps: T.Texture[] = [];
  const variants = new Map<T.MeshStandardMaterial,T.MeshStandardMaterial>();
  const swaps = new Map<T.Mesh, {base: T.Material; variant: T.Material}>();
  function swap() {
    swaps.forEach(({base, variant}, mesh) => { mesh.material = wanted ? variant : base; });
  }
  function prepare() {
    if (!yard || !wanted || started || dead) return;
    started = true;
    state = 'loading';
    const loader = new T.TextureLoader();
    Promise.all(specs.map(async spec => {
      const tex = await loader.loadAsync('/materials/preview/' + spec.file);
      if (dead) { tex.dispose(); return tex; }
      tex.colorSpace = T.SRGBColorSpace;
      tex.wrapS = tex.wrapT = T.MirroredRepeatWrapping;
      tex.flipY = false;
      tex.anisotropy = 4;
      maps.push(tex);
      return tex;
    })).then(loaded => {
      if (dead || !yard) return;
      yard.traverse(obj => {
        if (!(obj instanceof T.Mesh) || !(obj.material instanceof T.MeshStandardMaterial) || !obj.material.map) return;
        const base = obj.material;
        const i = specs.findIndex(s => s.name === base.name);
        if (i < 0) return;
        let variant = variants.get(base);
        if (!variant) {
          const spec = specs[i];
          variant = base.clone();
          variant.customProgramCacheKey = () => 'visual-station-v1-' + i;
          variant.onBeforeCompile = shader => {
            shader.uniforms.stationTint = { value: loaded[i] };
            shader.fragmentShader = 'uniform sampler2D stationTint;\n' + shader.fragmentShader.replace(
              '#include <map_fragment>',
              `#include <map_fragment>
              vec3 sampleTint = texture2D(stationTint, vMapUv * ${spec.scale}).rgb;
              diffuseColor.rgb = mix(diffuseColor.rgb, sampleTint, ${spec.weight});`
            );
          };
          variants.set(base, variant);
        }
        swaps.set(obj,{base,variant});
      });
      state = variants.size >= specs.length ? 'active' : 'unavailable';
      if (state === 'active') swap();
    }).catch(() => { if (!dead) state = 'unavailable'; });
  }
  return {
    attach(group:T.Group) { yard = group; prepare(); },
    set(enabled:boolean):FinishState {
      if (enabled !== wanted) { wanted = enabled; prepare(); if (state === 'active') swap(); }
      return wanted ? state === 'off' ? 'loading' : state : 'off';
    },
    dispose() {
      dead = true; wanted = false; swap();
      variants.forEach(m => m.dispose());
      maps.forEach(tex => tex.dispose());
      swaps.clear(); variants.clear(); yard = undefined;
    },
  };
}
