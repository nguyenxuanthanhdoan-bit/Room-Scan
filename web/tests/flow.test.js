import test from 'node:test';
import assert from 'node:assert/strict';
import {recentRooms,lidarRequest} from '../src/flow.js';

const job={id:'first',source_id:'kitchen',status:'SUCCEEDED',created_at:'2026-12-18T16:00:00Z'};
const run={id:'detect',scene_id:'kitchen',job_id:'first',mode:'job',stage:'done',title:'Bếp · full',created:'2026-12-18T16:05:00Z'};
test('Two scans of the same kitchen remain distinct, with one history row per LiDAR job',()=>{
  const rows=recentRooms([run],[job,{...job,id:'second',created_at:'2026-12-18T16:04:00Z'}],[],{kitchen:'Bếp'});
  assert.deepEqual(rows.map(r=>r.id),['second','first']);
  assert.equal(rows[1].href,'/?view=rgbd&job=first');
  assert.equal(rows[1].name,'Bếp');
});
test('Keep non-LiDAR runs, active detection, and runs with an archived source job accessible',()=>{
  const rows=recentRooms([{...run,stage:'detecting'},{...run,mode:'sample',job_id:null,id:'rgb'},
    {...run,id:'archived',job_id:'gone'}],[job],[],{});
  assert.equal(rows.length,4);
  assert.ok(rows.some(r=>r.status==='Đang nhận diện'));
  assert.ok(rows.some(r=>r.method==='Không LiDAR' && r.href==='/?run=rgb'));
  assert.ok(rows.some(r=>r.href==='/?run=archived'));
});
test('Default LiDAR reconstruction uses the full scan and supports an explicit region',()=>{
  assert.deepEqual(JSON.parse(lidarRequest('kitchen').body),{source_id:'kitchen',region_id:'full',reflection_filter:true});
  assert.equal(JSON.parse(lidarRequest('kitchen','side').body).region_id,'side');
  assert.equal(JSON.parse(lidarRequest('kitchen','side',false).body).reflection_filter,false);
});
