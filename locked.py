from both import *
import heapq
def solve(n,start,goal,mask0,spacing=1):
 # Cardinal + diagonal with no corner cutting. Exhaust component for failed goals.
 mask=mask0[::spacing,::spacing]
 def index(p):return tuple(int(math.floor((v+d)*20/spacing+.5)) for v,d in zip(p[::-1],[41.5,37.5]))
 a=index(start);b=index(goal)
 out=dict(start=start,goal=goal,spacing=.05*spacing,expanded=0,path=[])
 if not mask[a]:
  return dict(out,status='reject_start',edgeCm=int(edge[ij(start)]),equipCm=int(eq[ij(start)]))
 D={a:0};par={a:None};fin=set();Q=[(0,a)]
 best=1e9
 while Q:
  _,p=heapq.heappop(Q)
  if p in fin:continue
  fin.add(p);i,j=p
  best=min(best,math.hypot(j*spacing*.05-37.5-goal[0],i*spacing*.05-41.5-goal[1]))
  if p==b:
   seq=[]
   while p is not None:
    seq.append(xy(p[0]*spacing,p[1]*spacing).round(4).tolist());p=par[p]
   seq.reverse();seq[0]=start;seq[-1]=goal
   return dict(out,status='connected',expanded=len(fin),path=seq)
  for dy,dx in ((0,1),(0,-1),(1,0),(-1,0),(1,1),(1,-1),(-1,1),(-1,-1)):
   v=(i+dy,j+dx)
   if v in fin or min(v)<0 or v[0]>=mask.shape[0] or v[1]>=mask.shape[1] or not mask[v]:continue
   if dx*dy and not (mask[i,v[1]] and mask[v[0],j]):continue
   k=(v[0]*spacing,v[1]*spacing)
   margin=min(float(edge[k]),float(eq[k]),float(risk[k])*.1)
   d=D[i,j]+(math.sqrt(2)if dx*dy else 1)*(1+8*max(0,1.1-margin/100)**2)
   if d<D.get(v,math.inf):
    D[v]=d;par[v]=(i,j)
    heapq.heappush(Q,(d+math.hypot(v[0]-b[0],v[1]-b[1]),v))
 return dict(out,status='disconnected',expanded=len(fin),closest=best)
if __name__=='__main__':
 res={}
 for n in [3,4,5,6,9]:
  start,goal=ends(n)
  if n==6:start=load('../baseline.json')['results'][5]['start'][:2]
  out={}
  for name,active,spacing in [('r12coarse',free,2),('r12',free,1),('combined',hard,1)]:
   r=solve(n,start,goal,active,spacing);out[name]=r;print(n,name,r['status'],r.get('closest'),r['expanded'],len(r['path']),flush=True)
  res[n]=out
 Path('../grid/locked.json').write_text(json.dumps(res))
