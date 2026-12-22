import {repairSource,outlineError} from './repairGeometry.js';

// An explicitly saved shell supersedes the detected boundary. A gap patch
// changes only that edge, and cannot by itself define a new room in empty space.
export function designScope(scan,room,draft) {
  const structure=room?.structure || scan;
  const source=repairSource(structure);
  const index=room?.index || 0;
  if (!source || (!source.closed && draft?.mode!=='shell')) return null;
  let outline=source.outline;
  let open=source.openEdges;
  if (draft?.mode==='shell') {
    outline=draft.outline;
    open=draft.openEdges;
  } else if (draft?.mode==='gaps') {
    const points=[],edges=[];
    const near=(a,b)=>Math.hypot(a[0]-b[0],a[1]-b[1])<0.001;
    for (let i=0;i<outline.length;i++) {
      const a=outline[i], b=outline[(i+1)%outline.length];
      const gap=source.gaps.find(g=>(near(g.start_xy,a)&&near(g.end_xy,b))||
        (near(g.end_xy,a)&&near(g.start_xy,b)));
      const patch=gap && draft.patches[gap.gap_id];
      if (open.includes(i) && !patch) edges.push(points.length);
      points.push(a);
      if (Array.isArray(patch)) points.push(patch);
    }
    outline=points;
    open=edges;
  }
  const error=outlineError(outline);
  if (error) throw new Error(error);
  const height=Number(draft?.height || source.height);
  if (!height) throw new Error('Cần nhập chiều cao trong Sửa phần thiếu.');
  return {
    scope:{run_id:scan.run_id,room_index:index,outline_xy:outline,open_edges:open,height_m:height},
    estimated:!source.measured && height===source.height, repaired:!!draft,
  };
}

export function resizePlan(scene,patch,original=scene) {
  const next={...scene,...patch};
  if (original.footprint_mm && (patch.width_mm || patch.depth_mm) && next.width_mm && next.depth_mm) {
    next.footprint_mm=original.footprint_mm.map(([x,y])=>[
      Math.round(x*next.width_mm/original.width_mm), Math.round(y*next.depth_mm/original.depth_mm),
    ]);
  }
  return next;
}
