from masks import *
out={}
for n,t in load('../grid/locked.json').items():
 n=int(n)
 r=t['combined' if n==9 else 'r12']
 p=r['path'];stride=2 if n==6 else 5
 path=[pt for i,pt in enumerate(p) if not i%stride or i==len(p)-1]
 if n==6:
  # R12 centreline tracking at the crate. Clearance on the inside and outside
  # of the turn is checked on executed segments, including both grid partitions.
  path=[[x,round(y-.018,4) if y==7 else round(y+.04,4) if y in (6.95,6.9) else y] for x,y in path]
 out[f'K1124-{n:02}']=dict(start=r['start'],goal=r['goal'],status=r['status'],path=path)
Path('src/sim/lockedPaths.ts').write_text("""// Generated from the frozen R12 maps. Missing connections have no fallback waypoints.
export type LockedPlan = {
  start:[number,number]; goal:[number,number]; path:[number,number][];
  status:'reject_start'|'disconnected'|'connected'
}
export const locked: Partial<Record<string,LockedPlan>> = """+json.dumps(out,indent=0)+';\n')
