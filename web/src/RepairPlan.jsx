import React, { useRef } from 'react';

const svgPoints = points => points.map(([x,y]) => x+','+(-y)).join(' ');
const line = (a,b) => ({x1:a[0],y1:-a[1],x2:b[0],y2:-b[1]});

export default function RepairPlan({source, draft, selected, select, move, invalid}) {
  const svg = useRef(null);
  const drag = useRef(null);
  const shell = draft.mode === 'shell';
  const ring = draft.outline;
  const points = [
    ...source.floorPoints,
    ...source.segments.flatMap(s => [s.start_xy,s.end_xy]),
    ...source.gaps.flatMap(g => [g.start_xy,g.end_xy]),
  ];
  const xs = points.map(p=>p[0]), ys = points.map(p=>-p[1]);
  const x = Math.min(...xs), y = Math.min(...ys);
  const w = Math.max(...xs)-x, h = Math.max(...ys)-y;
  const unit = Math.max(w,h,1)/100;
  const pad = unit*15;
  const grid = 'repair-grid-'+React.useId().replaceAll(':','');

  function handle(p,i) {
    const active = i === selected;
    return <circle key={i} className={'rp-handle'+(active?' active':'')}
      cx={p[0]} cy={-p[1]} r={unit*(active?2.6:1.95)}
      onPointerDown={event=>{
        event.preventDefault();
        select(i);
        svg.current.setPointerCapture(event.pointerId);
        drag.current = {index:i, moved:false};
      }}/>;
  }

  function onMove(event) {
    const current = drag.current;
    if (!current) return;
    const pos = new DOMPoint(event.clientX,event.clientY).matrixTransform(svg.current.getScreenCTM().inverse());
    const clamp = (n, min, max) => Math.round(1000*Math.max(min, Math.min(n,max))) / 1000;
    const margin = pad - 3*unit;
    move(current.index,[clamp(pos.x,x-margin,x+w+margin),-clamp(pos.y,y-margin,y+h+margin)],current.moved);
    current.moved = true;
  }

  return <div className="rp-plan">
    <svg ref={svg} aria-label="Chỉnh biên phòng trên mặt bằng" viewBox={[x-pad,y-pad,w+2*pad,h+2*pad].join(' ')}
      onPointerMove={onMove} onLostPointerCapture={()=>{drag.current=null;}}>
      <defs><pattern id={grid} width="0.5" height="0.5" patternUnits="userSpaceOnUse">
        <path d="M 0.5 0 H 0 V 0.5" stroke="#c9dbda" fill="none" vectorEffect="non-scaling-stroke"/>
      </pattern></defs>
      <rect x={x-pad} y={y-pad} width={w+2*pad} height={h+2*pad} fill={'url(#'+grid+')'}/>
      <polygon points={svgPoints(source.floorPoints)} fill="#deebe7" fillOpacity=".75"/>
      {source.segments.map((s,i) => s.kind !== 'unknown_gap' &&
        <line key={i} {...line(s.start_xy,s.end_xy)} className={s.kind==='observed_wall'?'rp-observed':'rp-inferred'}/>)}
      {shell ? <>
        <polygon points={svgPoints(ring)} fill={invalid?'#bd352e':'#3070c0'} fillOpacity=".12"/>
        {!draft.walls && draft.keepPatches && source.gaps.map(gap=>{
          const patch = draft.patches[gap.gap_id];
          const path = [gap.start_xy, ...(Array.isArray(patch)?[patch]:[]), gap.end_xy];
          return patch && <polyline key={gap.gap_id} className="rp-added" points={svgPoints(path)}/>;
        })}
        {ring.map((p,i) =>
          <line key={i} {...line(p,ring[(i+1)%ring.length])}
            className={'rp-edge'+(i===selected?' active':'')+(!draft.walls||draft.openEdges.includes(i)?' open':'')}
            onClick={()=>select(i)}/>)}
        {ring.map(handle)}
      </> : <>
        {source.gaps.map((gap,i) => {
          const patch = draft.patches[gap.gap_id];
          const path = [gap.start_xy, ...(Array.isArray(patch)?[patch]:[]), gap.end_xy];
          return <g key={gap.gap_id} className="rp-gap" onClick={()=>select(i)}>
            <title>{'Khoảng hở '+(i+1)}</title>
            {selected===i && <polyline className="rp-highlight" points={svgPoints(path)}/>}
            <polyline className={patch?'rp-added':'rp-missing'} points={svgPoints(path)}/>
            <polyline stroke="transparent" strokeWidth="18" points={svgPoints(path)}/>
          </g>;
        })}
        {source.gaps.map((g,i) => {
          if (i!==selected) return null;
          const bend = draft.patches[g.gap_id];
          return <g key={i}>
            {[g.start_xy,g.end_xy].map(([cx,cy],j)=>
              <circle key={j} cx={cx} cy={-cy} r={unit*1.7} fill="#fff" stroke="#174b55" strokeWidth={unit*0.7}/>)}
            {Array.isArray(bend) && handle(bend,i)}
          </g>;
        })}
      </>}
    </svg>
    <div className="rp-legend"><span>Đã quét</span>{!shell&&<span className="missing">Chưa nối</span>}<span className="added">Bổ sung</span><span>Ô 0,5 m</span></div>
  </div>;
}
