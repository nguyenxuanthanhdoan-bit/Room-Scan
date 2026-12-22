import test from 'node:test';
import assert from 'node:assert/strict';
import { repairSource, initialRepair, buildRepair, repairObj, savedShell } from '../src/repairGeometry.js';
import { designScope } from '../src/designScope.js';

const corners = [[0,0],[3,0],[3,1],[1,1],[1,4],[0,4]];
const scan = {
  run_id:'test', scene_id:'room',
  dimensions:{floor_elevation_z_m:-1.2, room_height_m:null},
  floor:{observed_polygon_xy:corners}, walls:[{z_max_m:1.36}],
  footprint:{is_closed:false, unknown_gaps:[
    {gap_id:'gap_00',start_xy:[0,0],end_xy:[3,0]},
    {gap_id:'gap_01',start_xy:[1,1],end_xy:[1,4]},
  ]},
};
const source = repairSource(scan);
const draft = initialRepair(source);

test('a saved shell on a partial scan transfers without patching any raw gaps',()=>{
  const saved={...draft,mode:'shell',outline:corners,openEdges:[1],ceiling:false,height:'2.4'};
  const original=JSON.stringify(scan);
  const shell=savedShell(source,saved);
  const {scope}=designScope(scan,null,saved);
  assert.deepEqual(scope.outline_xy,shell.footprint.vertices_xy);
  assert.equal(scope.room_index,0);
  assert.deepEqual(scope.open_edges,[1]);
  assert.equal(shell.footprint.segments[1].kind,'manual_open');
  assert.equal(shell.dimensions.footprint_area_m2,6);
  assert.equal(shell.dimensions.room_volume_m3,6*scope.height_m);
  assert.doesNotMatch(decodeURIComponent(shell.obj),/g (wall_1|ceiling)/);
  assert.equal(JSON.stringify(scan),original);
  assert.equal(savedShell(source,null),null);
  assert.equal(savedShell(source,draft),null);
  assert.equal(savedShell(source,{...saved,outline:[[0,0],[1,1],[1,0],[0,1]]}),null);
});

test('only selected gaps receive a patch, without changing measured data',()=>{
  assert.equal(source.height,2.56);
  assert.equal(source.measured,false);
  assert.equal(buildRepair(source,draft).surfaces.length,0);
  const patches = {gap_01:[0,1]};
  const patch = buildRepair(source,{...draft,patches});
  assert.deepEqual(patch.surfaces.map(s=>s.name),['gap_01_a','gap_01_b']);
  assert.equal(patch.area,null);
  assert.equal(scan.dimensions.room_height_m,null);
  const mixed = buildRepair(source,{...draft,patches,mode:'shell',walls:false,keepPatches:true});
  assert.deepEqual(mixed.surfaces.map(s=>s.name),['gap_01_a','gap_01_b','floor','ceiling']);
});

test('concave shell has matching cap and wall edges in both winding orders',()=>{
  for (const outline of [corners,corners.toReversed()]) {
    const model = buildRepair(source,{...draft,mode:'shell',outline});
    assert.equal(model.area,6);
    assert.equal(model.vertices.length,12);
    const edges = new Set();
    for (const {indices} of model.surfaces) {
      for (let i=0; i<indices.length; i++) {
        const start = indices[i], end = indices[i%3===2?i-2:i+1];
        assert.ok(start!==end && !edges.has(start+','+end));
        edges.add(start+','+end);
      }
    }
    for (const edge of edges) assert.ok(edges.has(edge.split(',').reverse().join(',')));
    const obj = repairObj(source,model);
    assert.equal(obj.match(/^f /gm).length,20);
    assert.equal(obj.match(/^v /gm).length,12);
  }
});

test('intentional open sides and disabled ceiling are absent from export',()=>{
  const model = buildRepair(source,{...draft,mode:'shell',ceiling:false,openEdges:[0]});
  const obj = repairObj(source,model);
  assert.doesNotMatch(obj,/g (wall_0|ceiling)/);
  assert.match(obj,/g wall_1/);
});

test('invalid height, self-intersection and backtracking cannot produce surfaces',()=>{
  for (const height of ['',0,Infinity,NaN]) assert.ok(buildRepair(source,{...draft,height}).error);
  for (const outline of [
    [[0,0],[2,2],[0,2],[2,0]],
    [[0,0],[3,0],[1,0],[1,1],[0,1]],
    [[0,0],[2,0],[2,0],[0,3]],
  ]) assert.ok(buildRepair(source,{...draft,mode:'shell',outline}).error);
  assert.equal(repairSource({...scan,dimensions:{floor_elevation_z_m:null}}),null);
});
