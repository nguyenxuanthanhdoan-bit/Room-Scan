import { ShapeUtils, Vector2, Vector3 } from 'three';
import { inRoom } from './roomSegmentation.js';

// Use surface area rather than just vertex count: scan resolution varies with
// distance. Only discard isolated fragments, never a small connected fixture.
export function removeFragments(position,faces) {
  const parent=Int32Array.from({length:position.count},(_,i)=>i);
  function root(i) {
    while (parent[i]!==i) {
      parent[i]=parent[parent[i]];
      i=parent[i];
    }
    return i;
  }
  for (let i=0;i<faces.length;i+=3) {
    const a=root(faces[i]);
    parent[root(faces[i+1])]=a;
    parent[root(faces[i+2])]=a;
  }
  const area=new Map();
  const a=new Vector3(), b=new Vector3(), c=new Vector3();
  for (let i=0;i<faces.length;i+=3) {
    a.fromBufferAttribute(position,faces[i]);
    b.fromBufferAttribute(position,faces[i+1]);
    c.fromBufferAttribute(position,faces[i+2]);
    const size=b.sub(a).cross(c.sub(a)).length()/2;
    const component=root(faces[i]);
    area.set(component,(area.get(component)||0)+size);
  }
  let largest=0;
  for (const size of area.values()) largest=Math.max(largest,size);
  const minimum=Math.min(0.025,largest*0.01);
  const kept=[];
  for (let i=0;i<faces.length;i+=3) {
    if (area.get(root(faces[i]))>=minimum) kept.push(faces[i],faces[i+1],faces[i+2]);
  }
  return kept;
}

// Patch only small, closed, nearly planar boundary loops. An open scan edge,
// doorway or a gap wrapping around furniture is not a planar hole.
function patchPinholes(vertices,faces) {
  const count = vertices.length/3;
  const boundary = new Map();
  for (let i=0;i<faces.length;i++) {
    const a=faces[i], b=faces[i%3===2 ? i-2 : i+1];
    const key=Math.min(a,b)*count+Math.max(a,b);
    if (boundary.has(key)) boundary.delete(key);
    else boundary.set(key,[a,b,i-i%3]);
  }
  const next=new Map();
  const adjacent=new Map();
  for (const [a,b,face] of boundary.values()) {
    next.set(b,next.has(b)?null:a);
    adjacent.set(b,face);
  }
  const visited=new Set();
  let filled=0;
  for (const start of next.keys()) {
    if (visited.has(start)) continue;
    const ids=[];
    let cursor=start;
    while (cursor!=null && next.has(cursor) && !visited.has(cursor)) {
      visited.add(cursor);
      ids.push(cursor);
      cursor=next.get(cursor);
    }
    if (cursor!==start || ids.length<3 || ids.length>40) continue;
    const points=ids.map(i=>new Vector3().fromArray(vertices,i*3));
    const origin=points[0].clone();
    for (const p of points) p.sub(origin);
    if (points.some(p=>points.some(q=>p.distanceToSquared(q)>0.18**2))) continue;
    const normal=new Vector3();
    for (let i=1;i<points.length-1;i++)
      normal.add(new Vector3().crossVectors(points[i],points[i+1]));
    if (normal.length()<1e-7) continue;
    normal.normalize();
    if (points.some(p=>Math.abs(p.dot(normal))>0.015)) continue;
    // An island's exterior loop winds the other way. Do not add a duplicate
    // surface on its back, even when the island fits the diameter threshold.
    const neighbors=new Vector3();
    for (const id of ids) neighbors.add(faceNormal(vertices,faces,adjacent.get(id)));
    if (neighbors.dot(normal)<=0) continue;
    const u=points[1].clone().normalize();
    const v=new Vector3().crossVectors(normal,u);
    const ring=points.map(p=>new Vector2(p.dot(u),p.dot(v)));
    const triangles=ShapeUtils.triangulateShape(ring,[]);
    if (triangles.length!==ids.length-2) continue;
    for (const [a,b,c] of triangles) faces.push(ids[a],ids[b],ids[c]);
    filled++;
  }
  return filled;
}

function faceNormal(vertices,faces,i) {
  const a=new Vector3().fromArray(vertices,faces[i]*3);
  const b=new Vector3().fromArray(vertices,faces[i+1]*3);
  const c=new Vector3().fromArray(vertices,faces[i+2]*3);
  return b.sub(a).cross(c.sub(a)).normalize();
}

const quantile=(array,q)=>array.sort((a,b)=>a-b)[Math.floor(q*array.length)];
const medianColor=(colors,indices)=>colors.length ?
  [0,1,2].map(c=>quantile(indices.map(i=>colors[i+c]),0.5)) : [];

// Back only observed wall runs of a corner-entry room. Offset each panel to
// the outside of the scan so the measured surfaces remain visible from inside.
function backWalls(vertices,colors,faces,room,z,floorColor) {
  const ring=room.footprint.vertices_xy.map(p=>new Vector2(...p));
  const outer=ring.map(p=>p.clone());
  const panels=[];
  for (let i=0;i<ring.length;i++) {
    if (room.open_edges.includes(i)) continue;
    const j=(i+1)%ring.length;
    const a=ring[i],b=ring[j];
    const length=b.distanceTo(a);
    const u=b.clone().sub(a).normalize();
    const n=new Vector2(-u.y,u.x);
    const samples=[],offsets=[];
    for (let k=0;k<vertices.length;k+=3) {
      const dx=vertices[k]-a.x, dy=vertices[k+1]-a.y;
      const along=u.x*dx+u.y*dy, depth=n.x*dx+n.y*dy;
      if (along<0 || along>length || Math.abs(depth)>0.16 || vertices[k+2]<z+0.1) continue;
      samples.push(k);
      offsets.push(depth);
    }
    if (samples.length<20) continue;
    const top=quantile(samples.map(k=>vertices[k+2]),0.99);
    if (top-z<0.5) continue;
    const depth=Math.min(0.16,0.015+Math.max(0,-quantile(offsets,0.03)));
    outer[i].addScaledVector(n,-depth);
    outer[j].addScaledVector(n,-depth);
    panels.push({edge:i,top_z_m:top,offset_m:depth,color:medianColor(colors,samples)});
  }
  for (const {edge:i,top_z_m:top,color} of panels) {
    const j=(i+1)%ring.length;
    const base=vertices.length/3;
    for (const [p,height] of [[outer[i],z],[outer[j],z],[outer[j],top],[outer[i],top]]) {
      vertices.push(p.x,p.y,height);
      colors.push(...color);
    }
    faces.push(base,base+2,base+1,base,base+3,base+2);
    // Connect the base to the floor without extending it across the doorway.
    for (const p of [outer[i],outer[j],ring[j],ring[i]]) {
      vertices.push(p.x,p.y,z);
      colors.push(...floorColor);
    }
    faces.push(base+4,base+5,base+6,base+4,base+6,base+7);
  }
  return panels.map(({color,...panel})=>panel);
}

// Bridge short gaps between actual floor samples. A full polygon would show
// floor colour through missing furniture and extend beyond incomplete walls.
function bridgeFloor(vertices,colors,faces,samples,ring,z) {
  const step=0.04;
  const x0=Math.min(...ring.map(p=>p[0])), y0=Math.min(...ring.map(p=>p[1]));
  const width=Math.ceil((Math.max(...ring.map(p=>p[0]))-x0)/step);
  const height=Math.ceil((Math.max(...ring.map(p=>p[1]))-y0)/step);
  if (width*height>500000) return 0;
  const stride=width+1;
  const measured=new Map(), fill=new Map();
  for (const i of samples) {
    const x=Math.round((vertices[i]-x0)/step), y=Math.round((vertices[i+1]-y0)/step);
    if (x>=0 && y>=0 && x<=width && y<=height) measured.set(y*stride+x,i);
  }
  // Only interpolate between measured endpoints, never between earlier fills.
  for (const [k,a] of measured) {
    const x=k%stride, y=Math.floor(k/stride);
    for (const [dx,dy] of [[1,0],[0,1],[1,1],[-1,1]]) {
      const delta=dy*stride+dx, length=step*Math.hypot(dx,dy);
      for (let n=1;n*length<=0.65;n++) {
        if (x+n*dx<0 || x+n*dx>width || y+n*dy>height) break;
        const b=measured.get(k+n*delta);
        if (b==null) continue;
        if (n>1 && Math.abs(vertices[a+2]-vertices[b+2])<0.055) {
          for (let j=0;j<=n;j++) {
            const id=k+j*delta;
            if ((fill.get(id)?.span??Infinity)>n*length)
              fill.set(id,{a,b,t:j/n,span:n*length});
          }
        }
        break;
      }
    }
  }
  // Give the patch one cell of overlap under measured triangles. Otherwise
  // rounding the endpoints to the grid leaves bright seams at oblique edges.
  const margin=new Map();
  for (const k of fill.keys()) {
    const x=k%stride,y=Math.floor(k/stride);
    for (let dy=-1;dy<=1;dy++) for (let dx=-1;dx<=1;dx++) {
      if (x+dx<0 || x+dx>width || y+dy<0 || y+dy>height) continue;
      const id=k+dx+stride*dy;
      if (!fill.has(id)) margin.set(id,fill.get(k));
    }
  }
  for (const [k,value] of margin) fill.set(k,value);
  const ids=new Map();
  function vertex(k) {
    if (ids.has(k)) return ids.get(k);
    const {a,b,t}=fill.get(k);
    ids.set(k,vertices.length/3);
    vertices.push(x0+(k%stride)*step,y0+Math.floor(k/stride)*step,z);
    if (colors.length) for (let i=0;i<3;i++) colors.push(colors[a+i]*(1-t)+colors[b+i]*t);
    return ids.get(k);
  }
  const start=faces.length;
  for (const k of fill.keys()) {
    const x=k%stride,y=Math.floor(k/stride);
    if (x===width || y===height) continue;
    const quad=[k,k+1,k+stride+1,k+stride];
    if (!quad.every(i=>fill.has(i) && inRoom(x0+(i%stride)*step,y0+Math.floor(i/stride)*step,ring,0))) continue;
    const [a,b,c,d]=quad.map(vertex);
    faces.push(a,b,c,a,c,d);
  }
  return (faces.length-start)/3;
}

// A thin backing sits below the sampled floor so existing colours remain
// visible. Its elevation and colour are derived only from this room.
export function finishSurfaces(vertices,colors,faces,room) {
  const holes=patchPinholes(vertices,faces);
  const floor=room.dimensions.floor_elevation_z_m;
  const floorIndices=new Set();
  for (let i=0;i<faces.length;i+=3) {
    const a=faces[i]*3,b=faces[i+1]*3,c=faces[i+2]*3;
    // Avoid tinting the fill with the wall or the base of a fixture.
    if (Math.abs(vertices[a+2]-floor)>=0.05 || Math.abs(vertices[b+2]-floor)>=0.05 ||
        Math.abs(vertices[c+2]-floor)>=0.05 || Math.abs(faceNormal(vertices,faces,i).z)<0.94) continue;
    floorIndices.add(a).add(b).add(c);
  }
  const samples=[...floorIndices];
  const report={small_holes_filled:holes,floor_backing_z_m:null,wall_backings:[]};
  if (samples.length<20) return report;
  const z=Math.min(floor,quantile(samples.map(i=>vertices[i+2]),0.05))-0.008;
  const ring=room.footprint.vertices_xy;
  if (!room.inferred_entry_width_m) {
    report.floor_patch_triangles=bridgeFloor(vertices,colors,faces,samples,ring,z);
    if (report.floor_patch_triangles) report.floor_backing_z_m=z;
    return report;
  }
  const tint=medianColor(colors,samples);
  report.wall_backings=backWalls(vertices,colors,faces,room,z,tint);
  const base=vertices.length/3;
  for (const [x,y] of ring) {
    vertices.push(x,y,z);
    colors.push(...tint);
  }
  const triangles=ShapeUtils.triangulateShape(ring.map(p=>new Vector2(...p)),[]);
  for (const [a,b,c] of triangles) faces.push(base+a,base+b,base+c);
  report.floor_backing_z_m=z;
  return report;
}
