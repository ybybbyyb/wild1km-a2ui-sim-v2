import {useEffect,useRef,useState} from 'react';
import {localLayers} from '../../sim/localLayers';
import {simRuntimeStore as store} from '../../sim/runtimeStore';

export function LocalLayers(){
  const ref=useRef<HTMLCanvasElement>(null);
  const [mode,set]=useState('off');
  const engine=store.engine;
  const available=engine?.getLocalObservations();
  const effective=mode==='memory'&&!available?.memory?'occupancy':mode;
  useEffect(()=>{
    if(!engine||effective==='off'||!available)return;
    let last=-Infinity;
    const draw=()=>{
      const now=performance.now();
      if(now-last<125&&engine.getSnapshot().status==='running')return;
      last=now;
      const canvas=ref.current,c=canvas?.getContext('2d');
      if(!c||!canvas)return;
      const layer=localLayers(engine);
      c.clearRect(0,0,200,200);
      if(!layer)return;
      const {cells,slope,rows,cols,minX,minY,stepX,stepY}=layer;
      const dx=200/cols,dy=200/rows;
      for(let i=0;i<cells.length;i++){
        const kind=cells[i];
        c.fillStyle=!kind?'#263649':kind===2?'#ff765b':
          effective==='slope'?'hsl('+Math.max(8,162-slope[i]*4.6)+' 64% 49%)':
          effective==='memory'?(kind===3?'#c1a4ff':'#426779'):'#469896';
        c.fillRect((i%cols)*dx,(rows-1-Math.floor(i/cols))*dy,Math.ceil(dx),Math.ceil(dy));
      }
      const [x,y,,yaw]=engine.getSnapshot().poseSlam;
      c.save();c.translate(((x-minX)/stepX+.5)*dx,200-((y-minY)/stepY+.5)*dy);c.rotate(-yaw);
      c.beginPath();c.moveTo(9,0);c.lineTo(-5,-5);c.lineTo(-3,0);c.lineTo(-5,5);c.closePath();
      c.strokeStyle='#102539';c.stroke();c.fillStyle='#fff';c.fill();c.restore();
    };
    draw();return store.subscribeFrame(draw);
  },[engine,effective,!!available,available?.memory]);
  if(!available)return null;
  return <div className="local-layers">
    <select className="cam-btn" aria-label="机载地图叠层" value={effective} onChange={e=>set(e.target.value)}>
      <option value="off">局部图层</option>
      <option value="occupancy">占据与未知</option><option value="slope">局部坡度</option>
      {available.memory&&<option value="memory">记忆覆盖</option>}
    </select>
    {effective!=='off'&&<aside>
      <b>机载局部图　↑ 北</b><span>{available.patch.stepX} m / 格</span>
      <canvas width="200" height="200" aria-label="机载观测栅格" ref={ref}/>
      <div>深蓝 未知　橙红 占据　白色 估计位姿</div>
      <div>{effective==='slope'?'绿 → 黄 → 橙　0° 至 34°':effective==='memory'?'紫色 CoReMem 精细覆盖':'青色 已观测地面'}</div>
    </aside>}
  </div>;
}
