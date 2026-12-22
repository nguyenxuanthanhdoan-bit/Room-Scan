// A LiDAR reconstruction and its detection pass share a job, not just a sample.
export function recentRooms(runs,jobs,sources,samples) {
  const names=new Map(sources.map(s=>[s.id,s.name]));
  const available=new Set(jobs.map(j=>j.id));
  const rows=jobs.map(j=>({
    id:j.id,href:'/?view=rgbd&job='+encodeURIComponent(j.id),source:j.source_id,
    name:names.get(j.source_id)||samples[j.source_id]||j.source_id,
    method:'LiDAR',time:j.created_at,
    status:j.status==='SUCCEEDED'?'':j.status==='FAILED'?'Lỗi dựng':'Đang dựng',
  }));
  for(const r of runs){
    if (available.has(r.job_id) && ['done','failed'].includes(r.stage)) continue;
    rows.push({id:r.job_id||r.id,href:'/?run='+encodeURIComponent(r.id),source:r.mode==='sample'||r.mode==='job'?r.scene_id:null,
      name:r.title.replace(/ · (full|[0-9]{8})$/,''),time:r.created,
      method:r.mode==='ply'?'PLY':r.mode==='job'?'LiDAR':r.mode==='phone'?'iPhone':'Không LiDAR',
      status:r.stage==='done'?'':r.stage==='failed'?'Lỗi dựng':r.mode==='job'?'Đang nhận diện':'Đang dựng'});
  }
  return rows.sort((a,b)=>Date.parse(b.time)-Date.parse(a.time));
}

export function lidarRequest(source,region='full',reflectionFilter=true){
  return {method:'POST',headers:{'Content-Type':'application/json'},
    body:JSON.stringify({source_id:source,region_id:region,reflection_filter:Boolean(reflectionFilter)})};
}
