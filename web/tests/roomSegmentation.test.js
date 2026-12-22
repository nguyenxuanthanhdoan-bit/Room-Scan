import test from 'node:test';
import assert from 'node:assert/strict';
import { segmentRooms, inRoom } from '../src/roomSegmentation.js';

const rectangle = [[0,0],[7,0],[7,4],[0,4]];
const edges = points=>points.map((p,i)=>[p,points[(i+1)%points.length]]);
function fixture(lines,polygon=rectangle) {
  return {
    scene_id:'fixture', run_id:'run',
    walls:lines.map((line,i)=>({wall_id:'wall_'+i,observed_intervals_xy:[line],z_max_m:1.4})),
    floor:{observed_polygon_xy:polygon}, ceiling:{observed_polygon_xy:polygon},
    dimensions:{floor_elevation_z_m:-1,ceiling_elevation_z_m:1.6,room_height_m:2.6},
    footprint:{is_closed:false},
  };
}

test('a shared partition splits two rooms, including a reversed wall and a dangling corridor',()=>{
  const scan=fixture([...edges(rectangle),[[3,4],[3,0]],[[7,4],[10,4]],[[10,4],[10,5]]]);
  const original=JSON.stringify(scan);
  const rooms=segmentRooms(scan);
  assert.deepEqual(rooms.map(r=>r.shell.area),[16,12]);
  assert.ok(rooms.every(r=>r.structure.dimensions.room_height_m===2.6));
  assert.equal(inRoom(6,2,rooms[0].structure.footprint.vertices_xy),true);
  assert.equal(inRoom(2,2,rooms[0].structure.footprint.vertices_xy),false);
  assert.equal(inRoom(9,4,rooms[0].structure.footprint.vertices_xy),false);
  assert.equal(JSON.stringify(scan),original);
});

test('disjoint rooms share the floor, only one has an observed ceiling',()=>{
  const left=[[0,0],[2,0],[2,4],[0,4]], right=[[4,0],[7,0],[7,4],[4,4]];
  const scan=fixture([...edges(left),...edges(right)]);
  scan.ceiling.observed_polygon_xy=left;
  const rooms=segmentRooms(scan);
  assert.equal(rooms.length,2);
  assert.equal(rooms[0].structure.dimensions.room_volume_m3,null);
  assert.ok(!rooms[0].shell.surfaces.some(s=>s.name==='ceiling'));
  assert.equal(rooms[1].structure.dimensions.room_volume_m3,20.8);
});

test('a gap in a shared partition separates rooms but remains open in both shells',()=>{
  const scan=fixture(edges(rectangle));
  scan.walls.push({wall_id:'partition',observed_intervals_xy:[[[3,0],[3,1]],[[3,2],[3,4]]]});
  const rooms=segmentRooms(scan);
  assert.deepEqual(rooms.map(r=>r.shell.area),[16,12]);
  for (const {structure,shell} of rooms) {
    const [opening]=structure.open_edges;
    assert.equal(structure.open_edges.length,1);
    assert.ok(!shell.surfaces.some(s=>s.name==='wall_'+opening));
    assert.ok(shell.surfaces.some(s=>s.name==='floor'));
    assert.equal(structure.footprint.unknown_gaps.length,1);
    assert.equal(structure.footprint.segments.filter(s=>s.kind==='unknown_gap').length,1);
  }
});

test('short corner gaps are explicit, while a missing outer wall cannot produce a shell',()=>{
  const lines=edges(rectangle);
  lines[0]=[[0.1,0],[6.9,0]];
  const [room]=segmentRooms(fixture(lines));
  assert.equal(room.shell.area,28);
  assert.ok(room.structure.boundary_coverage<1);
  assert.equal(room.structure.footprint.segments.filter(s=>s.kind==='inferred_intersection').length,2);
  assert.deepEqual(segmentRooms(fixture(lines.slice(1))),[]);
  const scan=fixture(lines);
  scan.walls[0].observed_intervals_xy=[[[0,0],[2,0]],[[3,0],[7,0]]];
  assert.deepEqual(segmentRooms(scan),[]);
  scan.dimensions.floor_elevation_z_m=null;
  assert.deepEqual(segmentRooms(scan),[]);
});

test('rotated concave outline is preserved regardless of wall order',()=>{
  const corners=[[0,0],[4,0],[4,3],[3,3],[3,4],[0,4]];
  const rotated=corners.map(([x,y])=>[0.6*x-0.8*y+5,0.8*x+0.6*y-3]);
  const [room]=segmentRooms(fixture(edges(rotated).reverse(),rotated));
  assert.ok(Math.abs(room.shell.area-15)<1e-6);
  assert.equal(room.structure.footprint.vertices_xy.length,6);
});

test('a corner entrance can lead into an open corridor without creating a wall at the door',()=>{
  const ring=[[0,0],[1.8,0],[1.8,1.8],[0,1.8]];
  const lines=[
    [[0.88,0],[1.8,0]], [[1.8,-2.5],[1.8,1.8]],
    [[1.68,1.8],[-1.8,1.8]], [[0,1.73],[0,-0.08]],
  ];
  const scan=fixture(lines,ring);
  scan.ceiling={};
  const [room]=segmentRooms(scan);
  assert.ok(Math.abs(room.shell.area-3.24)<1e-6);
  assert.equal(room.structure.dimensions.room_height_m,null);
  assert.equal(room.structure.dimensions.room_volume_m3,null);
  assert.ok(Math.abs(room.structure.inferred_entry_width_m-0.88)<1e-6);
  const [edge]=room.structure.open_edges;
  assert.ok(room.shell.surfaces.every(s=>s.name!=='wall_'+edge && s.name!=='ceiling'));
  lines[0]=[[1.35,0],[1.8,0]];
  assert.deepEqual(segmentRooms(fixture(lines,ring)),[]);
  lines[0]=[[0.88,0],[1.8,0]];
  lines[2]=[[1.68,1.8],[0.75,1.8]];
  assert.deepEqual(segmentRooms(fixture(lines,ring)),[]);
});

test('competing wall across the floor must be supported in this room, even with many points outside',()=>{
  const box=[[0,0],[3,0],[3,3],[0,3]];
  const diagonal=[[-1,0.15],[4,0.65]];
  const scan=fixture([...edges(box),diagonal],box);
  scan.walls.forEach((w,i)=>w.snapping={applied:i!==4});
  const positions=[], normals=[];
  function surface(start,end,line) {
    for (let x=start;x<end;x+=0.05) for (let z=-0.9;z<1.5;z+=0.05) {
      positions.push([x,line(x),z]);
      normals.push([0,1,0]);
    }
  }
  const attr=arr=>({get count(){return arr.length;},getX:i=>arr[i][0],getY:i=>arr[i][1],getZ:i=>arr[i][2]});
  const geometry={attributes:{position:attr(positions),normal:attr(normals)}};
  const slope=x=>0.25+0.1*x;
  surface(-3,0,slope);
  surface(0,0.7,slope);
  const initial=segmentRooms(scan)[0].structure;
  assert.ok(initial.footprint.area_m2<8);
  assert.ok(!segmentRooms(scan,geometry)[0].structure.boundary_correction);
  surface(0,3,()=>0);
  const [fixed]=segmentRooms(scan,geometry);
  assert.equal(fixed.shell.area,9);
  assert.equal(fixed.structure.boundary_correction.selected_wall,'wall_0');
  assert.equal(fixed.structure.footprint.vertices_xy.length,4);
  // Both walls now have strong evidence. Do not force a rectangle.
  surface(0.7,3,slope);
  assert.equal(segmentRooms(scan,geometry)[0].structure.footprint.area_m2,initial.footprint.area_m2);
});
