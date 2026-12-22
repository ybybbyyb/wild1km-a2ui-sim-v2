const sceneId = 'indoor_kosmo1124'
const base = '?scene=' + sceneId + '&visual=solid'
export const mapped = base + '&nav=mapped'
export const walkthrough = mapped + '&walk=1&light=side'
export const strategies = {
  frontier: ['滚动深度图与前沿', '只向已观测、能停稳的前沿内侧移动。'],
  topology: ['视觉地标与拓扑图', '地标只用于识别重访。每条边都须重新核实落脚面。'],
  reactive: ['短时视野反应', '只使用近期视野内的净空和支撑。没有安全走廊就停。']
} as const
export type Strategy = keyof typeof strategies
export const mapless = (id: Strategy) => base + '&nav=mapless&strategy=' + id
export function selectMode(search:string):'mapped'|'invalid'|Strategy {
  const q = new URLSearchParams(search)
  if (q.getAll('nav').length>1) return 'invalid'
  if (!q.has('nav') || q.get('nav')==='mapped') return q.has('strategy')?'invalid':'mapped'
  if(q.get('nav')!=='mapless'||q.get('scene')!==sceneId||q.get('visual')!=='solid')return 'invalid'
  const expected = ['scene','visual','nav','strategy']
  if([...q.keys()].some(k=>!expected.includes(k)||q.getAll(k).length!==1))return 'invalid'
  const s = q.get('strategy')??'frontier'
  return Object.hasOwn(strategies,s) ? s as Strategy : 'invalid'
}
// Renderer contract only. Never pass asset URLs or transforms to the planner.
export const visual = {
  url: '/assets/indoor-scans/'+sceneId+'/solid_trench_candidate.glb',
  sha: 'dc28fd79b807e9005738b8ff0f67d33807980dd30d83538203cde302f09d5bac',
  // Standstill illustration at the existing cable trench bookmark, in survey metres
  eye:[22.3,-3.5,1.50], yaw:45, pitch:-30
} as const
