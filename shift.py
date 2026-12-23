from masks import *
def translate(A,i,j):
 v=np.roll(A,(i,j),axis=(0,1))
 if i>0:v[:i]=False
 if i<0:v[i:]=False
 if j>0:v[:,:j]=False
 if j<0:v[:,j:]=False
 return v
# No solver or renderer reads these diagnostic arrays. Exclude validity to give each hypothetical registration its best case.
report={}
for key in ('rigid','ground_relative','equipment_relative'):
 data=[]
 for i in range(-6,7,2):
  for j in range(-6,7,2):
   if key=='rigid':m=translate(phys,i,j)
   if key=='ground_relative':m=translate(support,i,j)&equip&(proxy==0)
   if key=='equipment_relative':m=translate(equip,i,j)&support&(proxy==0)
   a,_=ndi.label(m)
   row=dict(xCm=j*5,yCm=i*5,connected=[],startOK=[])
   for n in (3,4,5,9):
    p,q=ends(n);src=a[ij(p)];y,x=ij(q)
    if src:row['startOK'].append(n)
    if src and any(a[y+dy,x+dx]==src and math.dist(xy(y+dy,x+dx),q)<=.65 for dy in range(-13,14)for dx in range(-13,14)):row['connected'].append(n)
   data.append(row)
 report[key]=data
 print(key,[(n,sum(n in r['connected']for r in data),sum(n in r['startOK']for r in data)) for n in (3,4,5,9)])
Path('../alignment.json').write_text(json.dumps(report,indent=2))
