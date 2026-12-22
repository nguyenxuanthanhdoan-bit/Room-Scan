import React, {useEffect,useMemo,useState} from 'react';
import {repairSource} from './repairGeometry.js';
import {readDraft} from './RoomRepair.jsx';
import {designScope} from './designScope.js';
import RoomEditor, {Plan,label} from './RoomEditor.jsx';

export default function RoomPipeline({selection,run,getJson,tab,show}) {
  const {scan,room,retained,clean,missing,error}=selection;
  const [state,setState]=useState(null);
  const [retry,refresh]=useState(0);
  const input=useMemo(()=>{
    if (missing || error) return {error:error || 'Không tìm thấy phòng đã chọn. Hãy chọn lại trên mô hình 3D.'};
    if (!scan || (room && !retained)) return null;
    try {
      const source=repairSource(room?.structure || scan);
      const draft=source && readDraft(source);
      return designScope(scan,room,draft) || {manual:true};
    } catch(e) {return {error:e.message};}
  },[scan,room,retained,missing,error,retry]);
  useEffect(()=>{
    if (!input?.scope) return;
    const abort=new AbortController();
    const data=new FormData();
    data.set('scope',JSON.stringify(input.scope));
    if (retained) data.set('retained',new Blob([retained]),'vertices.bin');
    getJson('/api/studio/runs/'+run.id+'/project-room',{method:'POST',body:data,signal:abort.signal})
      .then(result=>{if(!abort.signal.aborted) setState({input,result});})
      .catch(e=>{if(!abort.signal.aborted) setState({input,error:e.message});});
    return ()=>abort.abort();
  },[input,run.id,retained,getJson]);
  const current=state?.input===input ? state : null;
  const failure=input?.error || current?.error;
  const data=current?.result;
  if (failure) return <div className="ar-center"><p role="alert">{failure}</p>
    <button className="ar-next" onClick={()=>show('mesh')}>Quay lại mô hình</button>
    <button onClick={()=>refresh(retry+1)}>Thử lại</button></div>;
  if (!data && !input?.manual) return <div className="ar-center" role="status"><span className="spinner"/>
    Đang chiếu cửa và đồ đạc lên biên phòng đã chọn…</div>;
  const scene=data?.room.scene;
  const id=scene?.id || run.id+'-manual';
  const title=scene?.title || run.title+' · Nhập tay';
  return <div className="ar-pipeline">
    <div className="ar-scope">
      <div><b>{title.replace(' · full · ',' · ')}</b>
      {scene && <p>{data.area_m2.toLocaleString('vi-VN',{maximumFractionDigits:2})} m² theo biên
        {room && (clean?' · Đã hậu kỳ':' · Cắt thô')}{input.repaired?' · Đã áp dụng bản sửa đã lưu':''}
        {' · '}{data.views} ảnh · {scene.openings.length} cửa · {scene.obstacles.length} vật cản</p>}</div>
      <button className="ar-link" onClick={()=>show('mesh')}>← Xem lại 3D</button>
    </div>
    {input.manual && <p className="ar-warn">Chưa có biên kín cho vùng này. Chọn một phòng hoặc lưu vỏ trong Sửa phần thiếu. Bạn cũng có thể nhập số đo thực để tạo mặt bằng chữ nhật.</p>}
    {input.estimated && <p className="ar-warn">Chưa thấy trần. Chiều cao gợi ý {scene.height_mm} mm lấy từ đỉnh tường. Hãy kiểm tra trước khi chuyển.</p>}
    {data?.warnings.map((warning,i)=><p key={i} className="ar-warn">{warning}</p>)}
    {tab==='boxes' ? <>
      {scene && <div className="ar-detected"><Plan scene={scene}/>
        <section><h3>Trong vùng đã chọn</h3>
        {scene.openings.concat(scene.obstacles).map(o=><p key={o.id}>{label(o)} · {o.width_mm} × {o.depth_mm || o.height_mm} mm</p>)}
        {!scene.openings.length && !scene.obstacles.length && <p>Chưa đủ bằng chứng 3D để đặt cửa hoặc đồ đạc.</p>}
</section></div>}
      {run.files.boxes && <details className="ar-original" open={!scene}>
        <summary>Ảnh nhận diện gốc · Toàn bộ lượt quét</summary>
        <a className="ar-evidence" href={run.files.boxes} target="_blank" rel="noreferrer"><img alt="Nhận diện trên ảnh gốc" src={run.files.boxes}/></a>
      </details>}
    </> : <RoomEditor key={id} run={{id,title,scene_id:id,room:data?.room}} getJson={getJson}/>}
  </div>;
}
