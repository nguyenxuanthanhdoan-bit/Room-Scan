import { ShapeUtils, Vector2 } from 'three';

const distance = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1]);
const point = p => Array.isArray(p) && p.length === 2 && p.every(Number.isFinite);
const cross = (a, b, c) => (b[0]-a[0])*(c[1]-a[1]) - (b[1]-a[1])*(c[0]-a[0]);

function distanceToSegment(p, a, b) {
  const dx = b[0]-a[0], dy = b[1]-a[1];
  const t = ((p[0]-a[0])*dx + (p[1]-a[1])*dy) / (dx*dx + dy*dy || 1);
  const u = Math.max(0, Math.min(t, 1));
  return distance(p, [a[0]+dx*u, a[1]+dy*u]);
}

// The observed floor contour often has dozens of almost coincident sample points.
// Keep a small set of handles for the proposed outline. Never simplify the scan itself.
function floorOutline(structure) {
  const fp = structure.footprint;
  if (fp?.is_closed && fp.is_valid_polygon) return fp.vertices_xy;
  const outline = (structure.floor?.observed_polygon_xy || []).filter(point);
  while (outline.length > 3) {
    const errors = outline.map((p,i) =>
      distanceToSegment(p, outline.at(i-1), outline[(i+1) % outline.length]));
    const smallest = Math.min(...errors);
    if (smallest > 0.08) break;
    outline.splice(errors.indexOf(smallest), 1);
  }
  return outline;
}

export function repairSource(structure) {
  const floor = structure?.dimensions?.floor_elevation_z_m;
  if (!Number.isFinite(floor)) return null;
  const gaps = (structure.footprint?.unknown_gaps || []).filter(g =>
    point(g.start_xy) && point(g.end_xy) && distance(g.start_xy,g.end_xy) >= 0.01);
  const outline = floorOutline(structure);
  if (!gaps.length && outline.length < 3) return null;
  const measured = structure.dimensions.room_height_m;
  const tops = (structure.walls || []).map(w => w.z_max_m).filter(Number.isFinite);
  const estimate = Math.max(...tops) - floor;
  const height = measured ?? (estimate > 0 ? Math.round(estimate * 100) / 100 : '');
  return {
    floor, gaps, outline, height, measured: Number.isFinite(measured),
    openEdges:structure.open_edges || [],
    id: structure.boundary_correction ? structure.run_id+'-wall-'+structure.boundary_correction.selected_wall : structure.run_id,
    scene: structure.scene_id,
    closed: !!structure.footprint?.is_closed,
    segments: structure.footprint?.segments || [],
    floorPoints: structure.floor?.observed_polygon_xy || [],
  };
}

export function initialRepair(source) {
  return {
    mode: source.gaps.length ? 'gaps' : 'shell',
    height: source.height, patches: {}, outline: source.outline,
    floor: true, ceiling: true, walls: true, openEdges: source.openEdges,
  };
}

// Start with a movable right angle. Nearly axial segments need an offset handle.
export function bendPoint({start_xy: a, end_xy: b}) {
  const dx = b[0]-a[0], dy = b[1]-a[1];
  if (Math.min(Math.abs(dx),Math.abs(dy)) > 0.05) return [a[0], b[1]];
  return [(a[0]+b[0]-dy*0.3)/2, (a[1]+b[1]+dx*0.3)/2];
}

function intersects(a,b,c,d) {
  if (cross(a,b,c)*cross(a,b,d) < 0 && cross(c,d,a)*cross(c,d,b) < 0) return true;
  return Math.min(distanceToSegment(a,c,d), distanceToSegment(b,c,d),
                  distanceToSegment(c,a,b), distanceToSegment(d,a,b)) < 1e-6;
}

export function outlineError(points) {
  if (points.length < 3 || !points.every(point)) return 'Cần ít nhất ba góc hợp lệ.';
  const n = points.length;
  for (let i=0; i<n; i++) {
    const a = points[i], b = points[(i+1)%n], c = points[(i+2)%n];
    if (distance(a,b) < 0.01) return 'Hai góc quá sát nhau. Kéo tách hoặc xóa một góc.';
    if (distanceToSegment(c,a,b) < 1e-6 || distanceToSegment(a,b,c) < 1e-6)
      return 'Hai cạnh bị chồng lên nhau. Hãy di chuyển góc giữa.';
    for (let j=i+2; j<n; j++) {
      if (i===0 && j===n-1) continue;
      if (intersects(a,b,points[j],points[(j+1)%n]))
        return 'Biên đang tự cắt. Kéo các góc để các cạnh không cắt nhau.';
    }
  }
  return '';
}

// All added surfaces share the input mesh's world coordinates (metres, Z up).
// The preview, separate OBJ and combined PLY use these same triangles.
export function buildRepair(source, draft) {
  const z = source.floor, h = Number(draft.height);
  if (!Number.isFinite(h) || h < 0.1 || h > 20)
    return {error:'Nhập chiều cao từ 0,1 đến 20 m.'};
  const top = z+h;
  const groups = [];
  let area = null;
  function wall(a,b,name) {
    const bottomA = [...a,z], bottomB = [...b,z], topA = [...a,top], topB = [...b,top];
    groups.push({name, vertices:[bottomA,bottomB,topB, bottomA,topB,topA]});
  }
  if (draft.mode === 'gaps' || (!draft.walls && draft.keepPatches)) {
    for (const gap of source.gaps) {
      const patch = draft.patches[gap.gap_id];
      if (!patch) continue;
      const a = gap.start_xy, b = gap.end_xy;
      if (patch === 'straight') wall(a,b,gap.gap_id);
      else {
        if (!point(patch) || distance(a,patch)<0.01 || distance(b,patch)<0.01 ||
            distanceToSegment(a,patch,b)<1e-6 || distanceToSegment(b,a,patch)<1e-6)
          return {error:'Góc nối bị trùng hoặc gập ngược. Kéo góc ra xa hai đầu.'};
        wall(a,patch,gap.gap_id+'_a');
        wall(patch,b,gap.gap_id+'_b');
      }
    }
  }
  if (draft.mode === 'shell') {
    const ring = draft.outline;
    const error = outlineError(ring);
    if (error) return {error};
    const points = ring.map(p => new Vector2(...p));
    const triangles = ShapeUtils.triangulateShape(points, []);
    const signedArea = ShapeUtils.area(points);
    area = Math.abs(signedArea);
    if (!triangles.length || area < 0.25) return {error:'Vùng sàn quá nhỏ. Hãy kiểm tra lại biên.'};
    for (const name of ['floor', 'ceiling']) {
      if (!draft[name]) continue;
      const elevation = name === 'floor' ? z : top;
      const vertices = [];
      for (const [a,b,c] of triangles) {
        // Earcut returns counterclockwise triangles. Wind both caps outwards.
        const order = name === 'floor' ? [a,c,b] : [a,b,c];
        for (const i of order) vertices.push([...ring[i],elevation]);
      }
      groups.push({name, vertices});
    }
    if (draft.walls) ring.forEach((a,i) => {
      if (draft.openEdges.includes(i)) return;
      const b = ring[(i+1)%ring.length];
      if (signedArea < 0) wall(b,a,'wall_'+i);
      else wall(a,b,'wall_'+i);
    });
  }
  // Share exact corners between caps and walls, without welding nearby scan points.
  const vertices = [], vertexIds = new Map();
  function vertexId(p) {
    const key = p.join(',');
    if (!vertexIds.has(key)) vertexIds.set(key,vertices.push(p)-1);
    return vertexIds.get(key);
  }
  const surfaces = groups.map(group=>({name:group.name,indices:group.vertices.map(vertexId)}));
  return {vertices, surfaces, area, floor:z, height:h};
}

export function repairObj(source, model) {
  const lines = ['# RoomScan - proposed geometry, metres, Z up', '# Run '+source.id];
  for (const p of model.vertices) lines.push('v '+p.join(' '));
  for (const {name,indices} of model.surfaces) {
    lines.push('g '+name);
    for (let i=0; i<indices.length; i+=3) {
      lines.push('f '+indices.slice(i,i+3).map(index=>index+1).join(' '));
    }
  }
  return lines.join('\n')+'\n';
}

// The scan stays immutable. A manually closed outline has its own metrics
// and export even when the original wall detector still reports gaps.
export function savedShell(source,draft) {
  if (!source || draft?.mode!=='shell') return null;
  const model=buildRepair(source,draft);
  if (!model.surfaces?.length) return null;
  const ring=draft.outline;
  const segments=ring.map((start_xy,i)=>{
    const end_xy=ring[(i+1)%ring.length];
    return {start_xy,end_xy,length_m:distance(start_xy,end_xy),
      kind:draft.openEdges.includes(i)?'manual_open':'manual_wall'};
  });
  return {
    footprint:{is_closed:true,vertices_xy:ring,segments},
    dimensions:{floor_elevation_z_m:source.floor,ceiling_elevation_z_m:source.floor+model.height,
      room_height_m:model.height,footprint_area_m2:model.area,room_volume_m3:model.area*model.height},
    obj:'data:text/plain;charset=utf-8,'+encodeURIComponent(repairObj(source,model)),
  };
}
