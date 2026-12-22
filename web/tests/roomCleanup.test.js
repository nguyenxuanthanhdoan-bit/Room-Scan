import test from 'node:test';
import assert from 'node:assert/strict';
import { BufferGeometry, Float32BufferAttribute, Mesh } from 'three';
import { PLYLoader } from 'three/addons/loaders/PLYLoader.js';
import { finishSurfaces } from '../src/roomCleanup.js';
import { exportPly } from '../src/repairMesh.js';
import { extractRoomPly } from '../src/roomMesh.js';
import { segmentRooms } from '../src/roomSegmentation.js';

test('patch only a small, closed planar hole, leaving exterior boundaries and open gaps intact',()=>{
  const room={dimensions:{floor_elevation_z_m:0}};
  for (const radius of [0.04,0.2]) {
    const vertices=[1,1,1,-1,1,1,-1,-1,1,1,-1,1,
      radius,radius,1,-radius,radius,1,-radius,-radius,1,radius,-radius,1];
    const faces=[];
    for (let i=0;i<4;i++) {
      const j=(i+1)%4;
      faces.push(i,j,j+4,i,j+4,i+4);
    }
    const result=finishSurfaces(vertices,[],faces,room);
    assert.equal(result.floor_backing_z_m,null);
    assert.equal(result.small_holes_filled,radius===0.04 ? 1 : 0);
    assert.equal(faces.length,radius===0.04 ? 30 : 24);
  }
  const island=finishSurfaces([0,0,1,0.02,0,1,0,0.02,1],[],[0,1,2],room);
  assert.equal(island.small_holes_filled,0);
});

test('clean PLY drops corridor and loose debris, keeps the doorway open and preserves the raw crop',()=>{
  const lines=[[[0.9,0],[2,0]],[[2,0],[2,2]],[[2,2],[0,2]],[[0,2],[0,0]]];
  const [room]=segmentRooms({
    walls:lines.map((line,i)=>({wall_id:String(i),observed_segment_xy:line,z_max_m:2})),
    dimensions:{floor_elevation_z_m:0},floor:{observed_polygon_xy:[[0,0],[2,0],[2,2],[0,2]]},
    footprint:{is_closed:false},
  });
  const vertices=[],faces=[];
  function grid(point) {
    const base=vertices.length/3;
    for (let i=0;i<=6;i++) for (let j=0;j<=6;j++) {
      const k=base+i*7+j;
      vertices.push(...point(i/6,j/6));
      if (i && j) faces.push(k-8,k-1,k,k-8,k,k-7);
    }
  }
  grid((x,y)=>[2*x,2*y,0]);
  for (const [[x,y],[u,v]] of lines) grid((t,h)=>[x+(u-x)*t,y+(v-y)*t,h*2]);
  // Even points inside the usual wall margin are excluded at the threshold.
  for (const y of [-2,-0.10,1]) {
    const k=vertices.length/3;
    vertices.push(0.3,y,0.4,0.31,y,0.4,0.3,y,0.41);
    faces.push(k,k+1,k+2);
  }
  const geometry=new BufferGeometry();
  geometry.setAttribute('position',new Float32BufferAttribute(vertices,3));
  geometry.setAttribute('color',new Float32BufferAttribute(vertices.map(()=>0.4),3));
  geometry.setIndex(faces);
  const input=exportPly(new Mesh(geometry));
  const raw=extractRoomPly(input,room.structure);
  const loader=new PLYLoader();
  assert.equal(loader.parse(raw).index.count/3,5*72+1);
  const report={};
  const projection={};
  const clean=loader.parse(extractRoomPly(input,room.structure,report,projection));
  assert.equal(projection.retained.length,vertices.length/3);
  assert.ok(projection.retained.slice(-9).every(i=>i===0));
  assert.equal(projection.retained.filter(Boolean).length,5*49);
  assert.equal(report.removed_triangles,1);
  assert.ok(report.floor_backing_z_m<0);
  assert.equal(report.wall_backings.length,4);
  assert.ok(report.wall_backings.every(p=>!room.structure.open_edges.includes(p.edge)));
  assert.equal(clean.attributes.color.count,clean.attributes.position.count);
  assert.ok(clean.attributes.position.array.every(Number.isFinite));
  assert.deepEqual(extractRoomPly(input,room.structure),raw);
});

test('local floor repair bridges supported gaps without laying a full floor under missing furniture',()=>{
  const vertices=[],faces=[],colors=[];
  for (const start of [0,0.48,1.6]) {
    const base=vertices.length/3;
    for (let x=0;x<=5;x++) for (let y=0;y<=5;y++) {
      vertices.push(start+x*0.04,y*0.04,0);
      colors.push(0.4,0.3,0.2);
      const k=base+x*6+y;
      if (x && y) faces.push(k-7,k-1,k,k-7,k,k-6);
    }
  }
  const size=vertices.length;
  const room={dimensions:{floor_elevation_z_m:0},footprint:{vertices_xy:[[0,0],[2,0],[2,2],[0,2]]}};
  const report=finishSurfaces(vertices,colors,faces,room);
  assert.ok(report.floor_patch_triangles>0);
  const xs=vertices.slice(size).filter((v,i)=>i%3===0);
  assert.ok(xs.some(x=>x>0.25 && x<0.44));
  assert.ok(!xs.some(x=>x>0.7 && x<1.6));
  assert.equal(colors.length,vertices.length);
});
