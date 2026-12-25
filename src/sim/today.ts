import { createDefaultUnderlyingModules } from './profiles';
import { isSeasonScene, loadSceneTerrain, loadSeasonScene, sampleTerrainHeight } from './terrainLoader';
import type { SceneId, SimConfig, TaskRoute, TerrainData } from './types';

type XY = [number, number];
export interface RunChoice {
  id: string;
  name: string;
  route: TaskRoute;
  preset: Partial<SimConfig>;
  extra?: boolean;
  blocked?: boolean;
  seed?: number;
  roadRock?: XY;
}

const mountainGoals: XY[] = [[-250,-31],[-280,-35],[-320,-34],[-210,-39],[-253,-42],[100,-288]];
const yard: [string,XY,XY,boolean?][] = [
  ['绕行站区',[114,-30],[215,-30]], ['站内通道',[131,-50],[131,-10]],
  ['绕行建筑',[150,-54],[170,-54]], ['门外改道',[114,-30],[114,-18]],
  ['长程规划',[-350,-360],[440,150]],
  ['关闭大门',[114,-30],[121,-30],true], ['近距离隔墙',[115,-30],[117,-30],true],
  ['围栏阻挡',[160,-64],[160,-56],true], ['建筑内部',[165,-47],[165,-54],true],
  ['墙边目标',[160,-63],[160,-61.42],true],
];
const labels: Record<string,string> = {target_trees:'林间', target_boundary:'边界', target_level:'平地',
  target_slope:'上坡', target_descent:'下坡'};

function pointRoute(t: TerrainData, id: string, start: XY, goal: XY): TaskRoute {
  const point = ([x,y]:XY): [number,number,number] => [x,y,sampleTerrainHeight(t,x,y)];
  const a=point(start), b=point(goal), d=Math.hypot(b[0]-a[0],b[1]-a[1]);
  return { route_id:id, start_idx:t.tasks.splits.dev[0].start_idx, goal_idx:-1, split:'dev',
    start_xyz:a, goal_xyz:b, goal_distance_m:d, initial_yaw_rad:Math.atan2(b[1]-a[1],b[0]-a[0]),
    elev_delta_m:b[2]-a[2], slope_ratio:Math.abs(b[2]-a[2])/d, max_nav_steps:3800,
    start_clearance_m:0,goal_clearance_m:0,corridor_obstacles:0,obstacle_types:{} };
}

export async function runChoices(t: TerrainData): Promise<RunChoice[]> {
  const scene=t.sceneId;
  const all = Object.values(t.tasks.splits).flat();
  const rows: RunChoice[]=[];
  const sim: Partial<SimConfig> = {slamId:'fast_livo2',speedMultiplier:1};
  if (isSeasonScene(scene)) {
    for (const seed of [201,202,203,204,101,102,103]) {
      const terrain = loadSeasonScene(scene,seed);
      rows.push({id:'seed-'+seed,name:(seed>=200?'测试':'训练')+' · '+seed, seed,
        route:terrain.tasks.splits.dev[0],preset:{dynamicObstacles:true}});
    }
    return rows;
  }
  if (scene==='highlands_1km' || scene==='wild_A') {
    const [x,y] = t.tasks.splits.dev[0].start_xyz;
    for (const [i,goal] of mountainGoals.entries()) {
      const route=pointRoute(t,'ridge_'+(i+1),[x,y],goal);
      const modes = scene==='highlands_1km' ? ['GLAM','漂移模拟'] : ['漂移模拟'];
      for(const mode of modes) rows.push({id:route.route_id+(mode==='GLAM'?'':'_sim'),
        name:mode+' · ('+goal.join(', ')+')',route,extra:true,
        preset:{...(mode==='GLAM'?{}:sim),customGoal:goal}});
    }
  }
  if (scene.startsWith('wild_')) {
    for(const [i,[name,start,goal,blocked]] of yard.entries()) {
      const route=pointRoute(t,'yard_'+(i+1),start,goal);
      const preset:Partial<SimConfig>={...sim, speedMultiplier:4,customGoal:goal,mappingId:'coremem_dual',
        rsiNavEnabled:false,underlyingModules:{...createDefaultUnderlyingModules('regime_cegis_54d'),controllerId:'baseline_astar'}};
      rows.push({id:route.route_id,name:'站区 · '+name,route,extra:true,blocked,preset});
      if(i===0) rows.push({id:route.route_id+'_go1',name:'站区 · '+name+' · Go1',route,
        extra:true,preset:{...preset,robotId:'go1_sss'}});
    }
  }
  if (scene==='hercules_outdoor') {
    const res=await fetch('/assets/today/hercules-cases.json');
    if(!res.ok) throw Error('无法加载 HERCULES 专项起终点');
    const cases:TaskRoute[] = await res.json();
    for (const item of cases) {
      const route={...pointRoute(t,item.route_id,[item.start_xyz[0],item.start_xyz[1]],
        [item.goal_xyz[0],item.goal_xyz[1]]), ...item, split:'dev' as const};
      rows.push({id:'forest_'+route.route_id,name:labels[route.route_id] ?? '随机 · '+route.route_id.slice(-2),
        route,extra:true,preset:sim});
    }
  }
  for(const route of all) {
    const name=route.route_id+' · '+route.goal_distance_m.toFixed(0)+' m';
    const preset:Partial<SimConfig>=scene==='ashara_drive'?{...sim,mappingId:'coremem_dual',
      rsiNavModuleId:'symbolic_guard_56',underlyingModules:createDefaultUnderlyingModules('symbolic_guard_56')}:
      scene==='hercules_outdoor'||scene==='ashara_miami'?sim:{};
    rows.push({id:'task_'+route.route_id, name,route,preset});
    if(scene==='ashara_drive'){
      const path=route.astar_path_xy_m ?? [route.start_xyz,route.goal_xyz];
      const mid=path[Math.floor(path.length/2)];
      rows.push({id:'obstacles_'+route.route_id,name:'加障 · '+name, route,roadRock:[mid[0],mid[1]],
        preset:{...preset,dynamicObstacles:true}});
    }
  }
  return rows;
}

// Derive a run-local terrain. Never mutate cached assets or the original task bank.
export function prepareRun(base:TerrainData, run:RunChoice) {
  let t=base;
  if (run.seed && isSeasonScene(base.sceneId)) t=loadSeasonScene(base.sceneId,run.seed);
  if (run.extra) {
    const splits=t.tasks.splits;
    t={...t,tasks:{...t.tasks,splits:{...splits,dev:[run.route,...splits.dev]}}};
  }
  if (run.roadRock) {
    const [x,y]=run.roadRock;
    t={...t,obstacles:[...t.obstacles,{kind:'rocks',x,y,z:0,radius:.95,scale:1,yaw:0,collidable:true,sourceId:'today_drive_mid'}]};
  }
  return {terrain:t,preset:{...run.preset,routeId:run.route.route_id},name:run.name};
}

export async function loadRun(scene:SceneId, id:string|null) {
  const terrain=await loadSceneTerrain(scene);
  if(!id) return {terrain,preset:{},name:''};
  const run=(await runChoices(terrain)).find(r=>r.id===id);
  if(!run) throw Error('找不到所选场景的路线');
  return prepareRun(terrain,run);
}
