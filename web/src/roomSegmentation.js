import { ShapeUtils, Vector2 } from 'three';
import { buildRepair, initialRepair, outlineError, repairSource } from './repairGeometry.js';

// Allow short extrapolations at corners, never a line across a whole missing wall.
const cornerReach = 0.22;
const mergeDistance = 0.045;
const minArea = 1.5;

function wallRuns(walls) {
  const runs = [];
  for (const wall of walls) {
    const intervals = wall.observed_intervals_xy ?? [wall.observed_segment_xy];
    for (const interval of intervals) {
      if (!interval?.every(p=>p?.length===2 && p.every(Number.isFinite)) || interval.length!==2) continue;
      const start = new Vector2(...interval[0]);
      const end = new Vector2(...interval[1]);
      const length = start.distanceTo(end);
      if (length<0.1) continue;
      runs.push({wall,start,end,length,dir:end.clone().sub(start).normalize(),cuts:[]});
    }
  }
  return runs;
}

function junctions(runs, allowEntry=false) {
  const nodes = [];
  function vertex(p) {
    const existing = nodes.find(n=>n.p.distanceTo(p)<mergeDistance);
    if (existing) return existing;
    const node = {id:nodes.length, p, links:new Map()};
    nodes.push(node);
    return node;
  }
  for (let i=0; i<runs.length; i++) {
    const a = runs[i];
    for (const b of runs.slice(i+1)) {
      const determinant = a.dir.cross(b.dir);
      if (Math.abs(determinant)<0.34) continue;
      const offset = b.start.clone().sub(a.start);
      const t = offset.cross(b.dir)/determinant;
      const u = offset.cross(a.dir)/determinant;
      const gapA=Math.max(-t,t-a.length,0);
      const gapB=Math.max(-u,u-b.length,0);
      if (Math.max(gapA,gapB)>cornerReach) {
        // One short wall can stop at the jamb, with its perpendicular wall
        // continuing past the entrance. Split at the measured endpoint too.
        const gap=Math.max(gapA,gapB);
        if (!allowEntry || gap<0.5 || gap>1.2 || Math.min(gapA,gapB)>0.12 ||
            Math.abs(determinant)<0.97) continue;
        const run=gapA>gapB ? a : b;
        const atStart=(gapA>gapB ? t : u)<0;
        const jamb=vertex(atStart ? run.start : run.end);
        const corner=vertex(a.start.clone().addScaledVector(a.dir,t));
        const edge={run,opening:'entry'};
        run.cuts.push({node:jamb,t:atStart ? 0 : run.length});
        if (gapA>gapB) b.cuts.push({node:corner,t:u});
        else a.cuts.push({node:corner,t});
        jamb.links.set(corner,edge);
        corner.links.set(jamb,edge);
        continue;
      }
      const node = vertex(a.start.clone().addScaledVector(a.dir,t));
      a.cuts.push({node,t});
      b.cuts.push({node,t:u});
    }
  }
  // A doorway can split the observed intervals of one partition. Create a
  // tentative separator only between aligned intervals of that same wall.
  // A later two-sided check prevents closing a gap in the outer perimeter.
  for (let i=1; i<runs.length; i++) {
    const a=runs[i-1], b=runs[i];
    if (a.wall!==b.wall) continue;
    const span=b.start.distanceTo(a.end);
    if (span<0.35 || span>1.2) continue;
    const direction=b.start.clone().sub(a.end).normalize();
    if (a.dir.dot(direction)<0.995 || b.dir.dot(direction)<0.995) continue;
    const left=vertex(a.end), right=vertex(b.start);
    const opening={run:a,opening:'partition'};
    a.cuts.push({node:left,t:a.length});
    b.cuts.push({node:right,t:0});
    left.links.set(right,opening);
    right.links.set(left,opening);
  }
  for (const run of runs) {
    const cuts = run.cuts.sort((a,b)=>a.t-b.t);
    for (let i=1; i<cuts.length; i++) {
      const a = cuts[i-1], b = cuts[i];
      if (a.node===b.node) continue;
      const observed = Math.min(b.t,run.length)-Math.max(a.t,0);
      if (observed < 0.04 || observed < (b.t-a.t)*0.55) continue;
      const edge = {run};
      a.node.links.set(b.node,edge);
      b.node.links.set(a.node,edge);
    }
  }
  return nodes;
}

// Remove spurs, then walk the face on the left of each directed edge. A shared
// partition can be traversed once in each direction by two different rooms.
function boundedFaces(nodes) {
  const leaves = nodes.filter(n=>n.links.size===1);
  while (leaves.length) {
    const leaf = leaves.pop();
    for (const neighbor of leaf.links.keys()) {
      neighbor.links.delete(leaf);
      if (neighbor.links.size===1) leaves.push(neighbor);
    }
    leaf.links.clear();
  }
  for (const node of nodes) {
    const angle = n => Math.atan2(n.p.y-node.p.y,n.p.x-node.p.x);
    node.neighbors = [...node.links.keys()].sort((a,b)=>angle(a)-angle(b));
  }
  const visited = new Set(), faces = [];
  for (const start of nodes) {
    for (const next of start.neighbors) {
      const face = [];
      let a=start, b=next;
      while (!visited.has(a.id+':'+b.id)) {
        visited.add(a.id+':'+b.id);
        face.push(a);
        const turns = b.neighbors;
        const c = turns.at(turns.indexOf(a)-1);
        a=b;
        b=c;
      }
      if (face.length<3 || new Set(face).size!==face.length) continue;
      const points = face.map(n=>n.p);
      const area = ShapeUtils.area(points);
      if (area<minArea || outlineError(points.map(p=>p.toArray()))) continue;
      faces.push({face,points,area});
    }
  }
  return faces;
}

function inside(x,y,ring) {
  let result = false;
  for (let i=0,j=ring.length-1; i<ring.length; j=i++) {
    const [ax,ay]=ring[j], [bx,by]=ring[i];
    if ((ay>y)!==(by>y) && x < (bx-ax)*(y-ay)/(by-ay)+ax) result=!result;
  }
  return result;
}

// Compare the room's triangles with the observed floor / ceiling envelopes.
// A ceiling seen only in a different room cannot establish this room's height.
function supported(points,polygon) {
  if (!polygon?.length) return false;
  let overlap=0;
  for (const triangle of ShapeUtils.triangulateShape(points,[])) {
    const [a,b,c]=triangle.map(i=>points[i]);
    // Sample each quarter of a triangle to avoid a single centroid deciding
    // the result when fixtures obscure the floor close to a wall.
    const center=a.clone().add(b).add(c).divideScalar(3);
    const area=Math.abs(ShapeUtils.area([a,b,c]))/4;
    for (const p of [a,b,c,center]) {
      if (inside((center.x+p.x)/2,(center.y+p.y)/2,polygon)) overlap+=area;
    }
  }
  return overlap >= 0.5*ShapeUtils.area(points);
}

function boundary(face) {
  const segments = [], walls = new Set();
  const openEdges = [];
  let perimeter=0, observed=0, entryWidth=0;
  for (let i=0; i<face.length; i++) {
    const a = face[i], b = face[(i+1)%face.length];
    const {run,opening} = a.links.get(b);
    walls.add(run.wall);
    const edge = b.p.clone().sub(a.p);
    const length = edge.length();
    edge.normalize();
    const project = p=>Math.max(0,Math.min(length,p.clone().sub(a.p).dot(edge)));
    const limits = [project(run.start),project(run.end)].sort((x,y)=>x-y);
    function add(start,end,kind) {
      if (end-start < 1e-6) return;
      segments.push({kind,wall_id:run.wall.wall_id,length_m:end-start,
        start_xy:a.p.clone().addScaledVector(edge,start).toArray(),
        end_xy:a.p.clone().addScaledVector(edge,end).toArray()});
    }
    perimeter+=length;
    if (opening) {
      add(0,length,'unknown_gap');
      openEdges.push(i);
      if (opening==='entry') entryWidth+=length;
      continue;
    }
    add(0,limits[0],'inferred_intersection');
    add(limits[0],limits[1],'observed_wall');
    add(limits[1],length,'inferred_intersection');
    observed+=limits[1]-limits[0];
  }
  return {segments,walls:[...walls],coverage:observed/perimeter,openEdges,entryWidth,
    wallCoverage:observed/(perimeter-entryWidth)};
}

function candidates(nodes, floor) {
  const faces=[];
  for (const candidate of boundedFaces(nodes)) {
    const {points,face}=candidate;
    const outline=boundary(face);
    if (outline.entryWidth) {
      if (outline.openEdges.length!==1 || outline.walls.length<4 ||
          outline.wallCoverage<0.92 || outline.coverage<0.78) continue;
    } else if (outline.coverage<0.85) continue;
    if (!supported(points,floor)) continue;
    // Reject thin strips between parallel planes, e.g. the two sides of a wall.
    const width = Math.min(...points.map((p,i)=>{
      const axis = points[(i+1)%points.length].clone().sub(p).normalize();
      const offsets = points.map(q=>axis.cross(q));
      return Math.max(...offsets)-Math.min(...offsets);
    }));
    if (width>=0.8) faces.push({...candidate,...outline,width});
  }
  return faces;
}

// Count occupied cells, not vertices. A dense patch at one end of a long
// fitted plane must not serve as evidence across the entire room.
function wallSupport(candidate,wall,geometry,floor,height) {
  const {position,normal}=geometry.attributes;
  const span=candidate.segments.filter(s=>s.wall_id===wall.wall_id);
  // The face walk may start midway along the candidate wall.
  const a=new Vector2(...span[0].start_xy);
  const axis=new Vector2(...span[0].end_xy).sub(a).normalize();
  const offsets=span.flatMap(s=>[s.start_xy,s.end_xy]).map(p=>new Vector2(...p).sub(a).dot(axis));
  const low=Math.min(...offsets);
  a.addScaledVector(axis,low);
  const length=Math.max(...offsets)-low;
  if (length<0.8 || length>100) return null;
  const cols=Math.ceil(length/0.16), rows=Math.ceil((height-0.2)/0.16);
  const cells=new Uint8Array(cols*rows);
  let occupied=0;
  for (let i=0;i<position.count;i++) {
    const z=position.getZ(i)-floor-0.1;
    if (z<0 || z>=height-0.2) continue;
    const x=position.getX(i)-a.x, y=position.getY(i)-a.y;
    const t=x*axis.x+y*axis.y;
    if (t<0 || t>=length || Math.abs(x*axis.y-y*axis.x)>0.12) continue;
    if (Math.abs(normal.getX(i)*axis.y-normal.getY(i)*axis.x)<0.8) continue;
    const cell=Math.floor(t/0.16)*rows+Math.floor(z/0.16);
    if (cells[cell]<2 && ++cells[cell]===2) occupied++;
  }
  return occupied/cells.length;
}

// A diagonal from a neighboring space can split a rectangular room, leaving
// a narrow sliver that fails the minimum-width test. Only reopen that choice
// when three walls agree and a second observed wall closes the same corners.
function verifyBoundary(scan,face,geometry) {
  const {floor_elevation_z_m:floor,room_height_m:height}=scan.dimensions;
  if (!geometry?.attributes.normal || !(height>=1 && height<=6) ||
      face.openEdges.length || face.walls.length!==4) return face;
  const oblique=face.walls.filter(w=>!w.snapping?.applied);
  if (oblique.length!==1) return face;
  const old=oblique[0];
  const nodes=junctions(wallRuns(scan.walls.filter(w=>w!==old)));
  const alternatives=candidates(nodes,scan.floor.observed_polygon_xy);
  if (alternatives.length!==1) return face;
  const next=alternatives[0];
  const added=next.walls.filter(w=>!face.walls.includes(w));
  if (next.openEdges.length || next.walls.length!==4 || added.length!==1 ||
      !added[0].snapping?.applied || next.area<=face.area || next.area>face.area*1.3) return face;
  const ring=next.points.map(p=>p.toArray());
  if (!face.points.every(p=>inRoom(p.x,p.y,ring,0.01))) return face;
  const before=wallSupport(face,old,geometry,floor,height);
  const after=wallSupport(next,added[0],geometry,floor,height);
  if (before==null || after==null || before>0.4 || after<0.55 || after-before<0.25) return face;
  // Discard intermediate intersections with dangling lines on a straight wall.
  next.points=next.points.filter((p,i,all)=>{
    const u=p.clone().sub(all.at(i-1)).normalize();
    const v=all[(i+1)%all.length].clone().sub(p).normalize();
    return u.dot(v)<1-1e-9;
  });
  next.correction={discarded_wall:old.wall_id,selected_wall:added[0].wall_id,
    previous_area_m2:face.area,previous_support:before,selected_support:after};
  return next;
}

export function segmentRooms(scan,geometry=null) {
  if (!scan?.walls?.length || !Number.isFinite(scan.dimensions?.floor_elevation_z_m)) return [];
  const rooms = [];
  const nodes = junctions(wallRuns(scan.walls));
  let faces = candidates(nodes,scan.floor?.observed_polygon_xy);
  // Keep a virtual opening only if both sides independently enclose a room.
  // Removing one separator can change the neighboring faces, so recompute them.
  while (faces.some(f=>f.openEdges.length)) {
    const seen = new Map();
    for (const {face,openEdges} of faces) {
      for (const i of openEdges) {
        const a=face[i], b=face[(i+1)%face.length];
        const edge=a.links.get(b);
        if (seen.has(edge)) seen.delete(edge);
        else seen.set(edge,[a,b]);
      }
    }
    if (!seen.size) break;
    for (const [a,b] of seen.values()) {
      a.links.delete(b);
      b.links.delete(a);
    }
    faces=candidates(nodes,scan.floor?.observed_polygon_xy);
  }
  if (!faces.length && !scan.footprint?.is_closed) {
    const expanded=junctions(wallRuns(scan.walls),true);
    faces=candidates(expanded,scan.floor?.observed_polygon_xy).filter(f=>f.entryWidth>0);
  }
  if (faces.length===1 && !scan.footprint?.is_closed)
    faces[0]=verifyBoundary(scan,faces[0],geometry);
  faces.sort((a,b)=>b.area-a.area);
  for (const {points,area,width,segments,walls,coverage,openEdges,entryWidth,correction} of faces) {
    const ring = points.map(p=>p.toArray());
    const height = supported(points,scan.ceiling?.observed_polygon_xy) ? scan.dimensions.room_height_m : null;
    const dimensions = {
      floor_elevation_z_m:scan.dimensions.floor_elevation_z_m,
      ceiling_elevation_z_m:height ? scan.dimensions.ceiling_elevation_z_m : null,
      room_height_m:height, footprint_area_m2:area, room_volume_m3:height ? area*height : null,
    };
    const index = rooms.length+1;
    const gaps = segments.filter(s=>s.kind==='unknown_gap').map((segment,i)=>({
      gap_id:(entryWidth?'entry_':'partition_')+i, start_xy:segment.start_xy, end_xy:segment.end_xy,
      span_m:segment.length_m, reason:entryWidth?'inferred_corner_entry':'unobserved_shared_partition',
    }));
    const structure = {
      scene_id:scan.scene_id, run_id:scan.run_id+'-room-'+index, source_run_id:scan.run_id,
      status:'AUTO_ROOM', method:'observed_wall_faces_v2', unit:'m', up_axis:'Z',
      inferred_entry_width_m:entryWidth || null,
      ...(correction && {boundary_correction:correction}),
      boundary_coverage:coverage, dimensions, walls,
      footprint:{is_closed:true,is_valid_polygon:true,vertices_xy:ring,segments,unknown_gaps:gaps,area_m2:area},
      open_edges:openEdges,
    };
    const source = repairSource(structure);
    const draft = initialRepair(source);
    const shell = buildRepair(source,{...draft,mode:'shell',ceiling:!!height});
    rooms.push({index,structure,source,shell:shell.error?null:shell,narrow:width<1.4});
  }
  // A scan already containing one validated room has native OBJ and JSON exports.
  if (scan.footprint?.is_closed && rooms.length===1) return [];
  return rooms;
}

// Limit the coloured scan to the selected polygon plus a thin band for wall thickness.
export function inRoom(x,y,ring,margin=0.10) {
  if (inside(x,y,ring)) return true;
  for (let i=0;i<ring.length;i++) {
    const [ax,ay] = ring[i], [bx,by] = ring[(i+1)%ring.length];
    const dx=bx-ax, dy=by-ay;
    const t=Math.max(0,Math.min(1,((x-ax)*dx+(y-ay)*dy)/(dx*dx+dy*dy)));
    if ((ax+dx*t-x)**2+(ay+dy*t-y)**2 <= margin**2) return true;
  }
  return false;
}
