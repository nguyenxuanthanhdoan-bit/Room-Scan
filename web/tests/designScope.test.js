import test from 'node:test';
import assert from 'node:assert/strict';
import {designScope, resizePlan} from '../src/designScope.js';

const outline=[[1,0],[3,0],[3,3],[0,3],[0,0]];
const scan={run_id:'scan',scene_id:'flat',dimensions:{floor_elevation_z_m:-1},walls:[],
  footprint:{is_closed:false}};
const room={index:2,structure:{...scan,run_id:'scan-room-2',walls:[{z_max_m:1.45}],
  open_edges:[4],footprint:{is_closed:true,is_valid_polygon:true,vertices_xy:outline,
  unknown_gaps:[{gap_id:'entry',start_xy:[0,0],end_xy:[1,0]}]}}};

test('design projection targets the selected room and never guesses the full scan',()=>{
  assert.equal(designScope(scan,null,null),null);
  const result=designScope(scan,room,null);
  assert.equal(result.scope.room_index,2);
  assert.equal(result.scope.run_id,'scan');
  assert.deepEqual(result.scope.open_edges,[4]);
  assert.equal(result.scope.height_m,2.45);
  assert.ok(result.estimated);
  assert.equal(designScope({...scan,dimensions:{}},null,null),null);
});

test('saved geometry and filled gaps supersede detected edges for design only',()=>{
  const adjusted=[[0,0],[1,0],[2,1],[2,2],[0,2]];
  const saved={mode:'shell',height:'2.6',outline:adjusted,openEdges:[0]};
  const result=designScope(scan,room,saved);
  assert.deepEqual(result.scope.outline_xy,adjusted);
  assert.deepEqual(result.scope.open_edges,[0]);
  assert.equal(result.scope.height_m,2.6);
  assert.equal(result.estimated,false);
  const closed=designScope(scan,room,{mode:'gaps',height:'2.6',patches:{entry:[0.5,-0.2]}});
  assert.deepEqual(closed.scope.open_edges,[]);
  assert.deepEqual(closed.scope.outline_xy.at(-1),[0.5,-0.2]);
  assert.deepEqual(room.structure.open_edges,[4]);
  assert.equal(room.structure.footprint.vertices_xy.length,5);
});

test('editing a dimension preserves the concave outline through intermediate input values',()=>{
  const s={width_mm:2000,depth_mm:3000,footprint_mm:[[0,0],[2000,0],[2000,1500],[1000,1500],[1000,3000],[0,3000]]};
  const empty=resizePlan(s,{width_mm:''});
  const edited=resizePlan(empty,{width_mm:2500},s);
  assert.deepEqual(edited.footprint_mm,[[0,0],[2500,0],[2500,1500],[1250,1500],[1250,3000],[0,3000]]);
});
