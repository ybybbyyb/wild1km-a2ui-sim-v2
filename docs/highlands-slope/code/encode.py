import numpy as np,json,os,sys,subprocess,cv2,shutil
from pathlib import Path
P=Path(sys.argv[1]);O=Path(os.environ['O']);f=json.load(open(P/'log.json'));tr=f['trace'];assert tr[-1]['outcome']=='arrived_clean'
order=np.argsort(np.array(f['frames'])[:,1],kind='stable');pts=np.array(f['frames'])[order,1];assert np.all(np.diff(pts)>=0);out=O/'Highlands-Slope-337m.mp4'
fps=24;timeline=np.arange(pts[0],pts[-1],1000/fps)
ids=np.searchsorted(pts,timeline,side='right')-1
e=subprocess.Popen(['ffmpeg','-loglevel','error','-y','-framerate',str(fps),'-f','image2pipe','-vcodec','mjpeg','-i','-','-vf','pad=1920:1080:8:4:color=0x091725','-threads','6','-c:v','libx264','-crf','19','-preset','veryfast','-pix_fmt','yuv420p','-movflags','+faststart',str(out)],stdin=subprocess.PIPE)
def file(i):return P/f'{order[i]:05d}.jpg'
for i in ids:e.stdin.write(file(int(i)).read_bytes())
e.stdin.close();assert e.wait()==0
print('done',len(ids),len(ids)/fps)
for k,at in [('start',pts[0]+450),('map',f['actions'][1]['at']+750),('picked',f['actions'][2]['at']+710),('walking',f['actions'][3]['at']+6800),('slope',min(tr,key=lambda r:abs(r['left']-6))['at']),('arrival',pts[-1]-520)]:
 i=np.argmin(abs(pts-at));shutil.copyfile(file(i),O/'frames'/(k+'.jpg'))
f['outputFrameCount']=len(ids);f['seconds']=len(ids)/fps
json.dump(f,open(O/'data/record.json','w'))
v=cv2.VideoCapture(str(out));assert v.get(3)==1920 and v.get(4)==1080
s=[];j=0
while v.grab():
 if j%24==0:
  q=v.retrieve()[1];s.append(cv2.PSNR(cv2.imread(str(file(ids[j]))),q[4:1075,8:1912]))
 j+=1
assert j==len(ids)
json.dump(dict(width=1920,height=1080,fps=fps,frames=j,duration=j/fps,checks=len(s),psnrMin=min(s)),open(O/'data/video.json','w'),indent=2)
