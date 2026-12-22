import React, {useState, useEffect, useMemo} from 'react';
import RoomPipeline from './RoomPipeline.jsx';
import RoomRepair from './RoomRepair.jsx';
import { RoomFiles, RoomPicker, useRooms } from './Rooms.jsx';
import './studio.css';
import {Flow,Gallery,Recent} from './Flow.jsx';
import {lidarRequest} from './flow.js';
import {repairSource} from './repairGeometry.js';

const api = '/api/studio/runs';
const param = new URLSearchParams(location.search);
const job = param.get('fromJob');
const stages = {queued:'Đang chờ',validating:'Kiểm tra dữ liệu quét',depth:'Lấy độ sâu từ ảnh',fusion:'Ghép bề mặt 3D',structure:'Tìm sàn, tường và trần',detecting:'Nhận diện cửa và đồ đạc',projecting:'Chiếu lên mặt bằng',done:'Hoàn tất',failed:'Chưa dựng được'};
const depth = {lidar:'LiDAR',stereo:'Stereo trên Mac',mapanything:'MapAnything · Colab','mapanything-local':'MapAnything · Trên Mac','mapanything-sample':'Mẫu · MapAnything',ply:'Mesh từ máy'};
const artifacts = {mesh:'Mesh PLY',mesh_before_reflection:'Mesh trước lọc phản chiếu · PLY',shell:'Vỏ OBJ',structure:'Cấu trúc JSON',outline:'Biên phòng',scene:'Phòng gốc JSON',details:'Chi tiết',plan:'Sơ đồ',boxes:'Ảnh nhận diện',detections:'Hộp 2D',filter:'Nhật ký ghép',reflection_report:'Báo cáo lọc phản chiếu · JSON'};
const status = {COMPLETE:'Đã khép biên',PARTIAL:'Biên chưa kín',INSUFFICIENT_EVIDENCE:'Thiếu dữ liệu'};
const modes = {sample:'Phòng mẫu',phone:'ZIP iPhone',ply:'Tệp PLY',...(job?{job:'LiDAR'}:{})};

function Upload({name,accept,caption,required=true,Icon}) {
  const [file,setFile] = useState('');
  return <label className="ar-upload">
    <Icon name="folder" size={25}/>
    <b>{file||caption}</b><span>{file?'Chọn tệp khác':'Chọn hoặc kéo thả tệp '+accept}</span>
    <input aria-label={caption} name={name} type="file" accept={accept} required={required}
      onChange={e=>setFile(e.target.files[0]?.name||'')}/>
  </label>;
}

function Source({samples,sources,start,sending,Icon,localMapAnything}) {
  const [mode,setMode]=useState(job?'job':'sample');
  const [depthMode,setDepthMode]=useState(localMapAnything?'mapanything':'stereo');
  useEffect(()=>{if(!localMapAnything && depthMode==='mapanything') setDepthMode('stereo');},[localMapAnything]);
  const [fresh,setFresh]=useState(false);
  const [method,setMethod]=useState('lidar');
  const [choice,choose]=useState('');
  const lidar=mode==='sample' && (sources.length?method==='lidar':!Object.keys(samples).length);
  const items=lidar?sources.map(s=>[s.id,s.name||s.id]):Object.entries(samples);
  const selected=items.some(([id])=>choice===id)?choice:items[0]?.[0];
  const regions=sources.find(s=>s.id===selected)?.regions||[];
  const phone=mode==='phone', ply=mode==='ply';
  return <form className="ar-panel ar-source" onSubmit={e=>{e.preventDefault();const body=new FormData(e.currentTarget);body.set('mode',lidar?'lidar':mode);start(body);}}>
    <h2><Icon name="scan"/>Dựng phòng mới</h2>
    <div className="ar-segment">{Object.entries(modes).map(([key,v])=><button key={key} type="button" aria-pressed={mode===key} onClick={()=>setMode(key)}>{v}</button>)}</div>
    <div key={mode} className="ar-stack">
      {phone && <>
        <p>Quét bằng RoomScanRecorder ở chế độ <b>RGB + Pose</b>. Gửi ZIP sang Mac bằng AirDrop.</p>
        <Upload name="scan" accept=".zip" caption="Mở ZIP từ iPhone" Icon={Icon}/>
        <details className="ar-options"><summary>Nâng cao · Cách tính độ sâu</summary><div className="ar-stack"><label>Độ sâu<select name="depth_mode" value={depthMode} onChange={e=>setDepthMode(e.target.value)}>
          <option value="mapanything" disabled={!localMapAnything}>{localMapAnything?'MapAnything · Tự chạy trên Mac':'MapAnything · Chưa tải model trên Mac'}</option>
          <option value="stereo">Stereo trên Mac · Nhanh, dự phòng</option>
          <option value="colab">MapAnything · Kết quả Colab</option>
        </select></label>
        {depthMode==='colab'?<><Upload name="predictions" accept=".zip" caption="ZIP dự đoán cùng lượt" Icon={Icon}/>
          <div className="ar-links"><a href="/api/studio/tools/notebook" download>Notebook Colab</a><a href="/api/studio/tools/engine" download>Bộ xử lý ZIP</a></div>
          <p>Chỉ dùng Colab khi bạn đồng ý tải ảnh phòng lên dịch vụ đó.</p>
        </>:depthMode==='mapanything'?<p>Chạy trực tiếp trên GPU Apple Silicon của máy Mac, không cần Colab. Khuyên dùng 40–150 ảnh.</p>
        :<p>Không cần LiDAR. Đi ngang chậm để mỗi vùng xuất hiện ở nhiều góc nhìn.</p>}</div></details>
      </>}
      {mode==='sample' && <>
        <Gallery items={items} selected={selected} choose={choose} Icon={Icon}/>
        <input type="hidden" name="source" value={selected||''}/>
        <div className="flow-method">
          {['lidar','rgb'].map((m,i)=><label key={m}>
            <input type="radio" name="method" value={m} checked={i===0?lidar:!lidar}
              disabled={i===0?!sources.length:!Object.keys(samples).length} onChange={()=>setMethod(m)}/>
            <span>{i===0?'Có LiDAR':'Không LiDAR'}<small>{i===0?'Dùng độ sâu đã quét':'Ước tính độ sâu từ ảnh'}</small></span>
          </label>)}
        </div>
        {!items.length&&!sending&&<p>Chưa có mẫu trên máy. Bạn có thể mở ZIP iPhone hoặc tệp PLY.</p>}
        {lidar&&<details className="ar-options"><summary>Nâng cao · Bộ lọc và vùng quét</summary>
          <div className="ar-stack">
            {regions.length>1&&<label>Vùng quét<select aria-label="Vùng quét" name="region" key={selected} defaultValue="full">{regions.map(r=><option key={r.id} value={r.id}>{r.name}</option>)}</select></label>}
            <label className="ar-tick"><input type="checkbox" name="reflection_filter" value="true" defaultChecked/>Lọc phản chiếu gương / kính</label>
          </div>
        </details>}
      </>}
      {mode==='job' && <><input type="hidden" name="source" value={job}/><p>Phân tích ảnh gốc của lượt LiDAR <b>{job.slice(0,8)}</b> và đưa cửa, đồ đạc vào mặt bằng.</p></>}
      {ply && <><Upload name="scan" accept=".ply" caption="Mở mesh để tách cấu trúc" Icon={Icon}/><p>Mesh theo mét, trục Z hướng lên. Thiếu ảnh gốc nên chỉ phân tích hình học.</p><a className="ar-link" href="/?view=rgbd&advanced=1">Chỉ xem PLY trong trình duyệt →</a></>}
      {!ply && !lidar && <details className="ar-options"><summary>Nâng cao · Bộ lọc và nhận diện</summary>
        <div className="ar-stack">
          {mode!=='job' && <label>Bộ lọc bề mặt<select name="clean" defaultValue="clean"><option value="clean">Làm sạch đa góc nhìn</option><option value="edges">Làm sạch, bỏ kiểm tra đa góc</option><option value="baseline">Gốc · Không lọc</option></select></label>}
          {mode!=='job' && <label className="ar-tick"><input type="checkbox" name="reflection_filter" value="true" defaultChecked/>Lọc phản chiếu gương / kính</label>}
          {!phone && <label className="ar-tick"><input type="checkbox" checked={fresh} onChange={e=>setFresh(e.target.checked)} name="redetect" value="true"/>Chạy lại Grounding DINO thay vì dùng nhận diện mẫu khớp ảnh</label>}
          {(phone||fresh) && <label>Số góc nhận diện tối đa<select name="views" defaultValue="12">{[4,8,12,24,40].map(n=><option key={n}>{n}</option>)}</select></label>}
        </div>
      </details>}
    </div>
    <button className="ar-primary" disabled={sending||(!selected && mode==='sample')}><Icon name="play" size={18}/>{sending?'Đang chuẩn bị…':ply?'Phân tích mesh':mode==='job'?'Nhận diện đồ đạc':'Dựng mô hình 3D'}</button>
    <small>Tệp và kết quả được lưu trên Mac.</small>
  </form>;
}

function Result({run:r,Viewer,Icon,getJson,tab,show,editing,setEditing}){
  const f=r.files;
  const [scan,setScan]=useState(null);
  const [scanError,setScanError]=useState('');
  useEffect(()=>{
    if (!f.structure) return;
    const controller=new AbortController();
    getJson(f.structure,{signal:controller.signal}).then(setScan).catch(e=>{
      if (e.name!=='AbortError') setScanError(e.message);
    });
    return ()=>controller.abort();
  },[f.structure,getJson]);
  const initial=param.get('run')===r.id && param.has('room') ?
    {index:Number(param.get('room')),clean:param.get('clean')==='1'}:null;
  const selection=useRooms(scan,f.mesh,initial);
  return <RoomResult {...{Viewer,Icon,getJson,tab,show,editing,setEditing,selection,scan,scanError}} run={r}/>;
}

export function RoomResult({run:r,Viewer,Icon,getJson,tab,show,editing,setEditing,selection,scan,scanError,connecting,footprint}){
  const [fit,reset]=useState(0);
  const [cut,cutaway]=useState(true);
  const [level,setLevel]=useState(67);
  const [showBeforeReflection,setShowBeforeReflection]=useState(false);
  const f=r.files;
  const is3d=tab==='mesh'||tab==='shell';
  const room=selection.room;
  const structure=room?.structure || scan;
  const repaired=selection.repaired;
  const dims=repaired?.dimensions || structure?.dimensions || r.dimensions || {};
  const shell=repaired?.obj || (selection.room ? selection.files.shell : f.shell);
  const hasBeforeReflection=Boolean(f.mesh_before_reflection);
  const viewingBeforeReflection=tab==='mesh'&&showBeforeReflection&&hasBeforeReflection;
  const modelUrl=tab==='mesh'?(viewingBeforeReflection?f.mesh_before_reflection:selection.mesh):shell;
  const rf=r.reflection_filter;
  const views={mesh:'Mô hình 3D',shell:'Vỏ phòng',outline:'Cấu trúc gốc',boxes:'Nhận diện'};
  const source=useMemo(()=>repairSource(structure),[structure]);
  const savedShell=selection.repairState.saved?.mode==='shell';
  const missing=!savedShell && !source?.closed;
  const needsRepair=missing && source?.outline.length>=3;
  const inViewer=tab==='mesh';
  const frozen=editing || connecting;
  const lidar=!!footprint;
  const pending=(f.structure && !scan && !scanError) || (selection.rooms.length>0 && !selection.mesh && !selection.error);
  const metric=(number,unit)=>Number.isFinite(number)?number.toLocaleString('vi-VN',{maximumFractionDigits:2})+' '+unit:'Chưa rõ';
  const planning=tab==='edit'||tab==='boxes';
  useEffect(()=>{
    if(lidar || !scan || selection.missing) return;
    const url=new URL(location.href);
    for(const [key,value] of Object.entries({run:r.id,room:room?.index||0,clean:selection.clean?1:0,step:tab}))
      url.searchParams.set(key,value);
    url.searchParams.delete('fromJob');
    history.replaceState(null,'',url);
  },[scan,r.id,room,selection.clean,selection.missing,tab]);
  return <>
    <div className="ar-panel ar-result" id="room-work">
      <div className="ar-head">
        <div><span className="ar-overline">{depth[r.depth]}{r.frame_count?'   /   '+r.frame_count+' ảnh':''}</span>
          <h2>{r.title.replace(/ · (full|[0-9]{8})$/,'')}</h2>
          {tab==='edit'?<p>Kiểm tra kích thước, cửa và vật cản trước khi bố trí nội thất.</p>:
            editing?<p>Kéo các góc theo tường, kiểm tra chiều cao rồi lưu đường biên.</p>:
            scan&&<p>{savedShell?'Đã lưu đường biên. Bạn có thể dùng bản sửa để chỉnh mặt bằng.':
              needsRepair?(inViewer?'Biên chưa kín. Chọn Sửa phần thiếu để vẽ lại theo tường.':'Về Mô hình 3D để sửa biên hoặc nhập số đo thực.') :
              missing?'Chưa có biên kín. Bạn có thể nhập số đo thực để tạo mặt bằng.':
              'Kiểm tra đúng phòng và đường biên trước khi tiếp tục.'}</p>}
        </div>
        {tab!=='edit' && !editing && scan && !(inViewer && savedShell) &&
          <button className={inViewer && needsRepair?'ar-link':'ar-next'} disabled={connecting||pending||!!selection.error}
            onClick={()=>show('edit')}>{connecting?'Đang chuyển…':missing?'Nhập số đo thủ công →':'Chỉnh mặt bằng →'}</button>}
      </div>
      {tab!=='edit' && <div className="ar-tabs">{!editing && Object.entries(views).map(([k,v])=>(k==='shell'?shell:k==='mesh'||(k==='boxes'&&lidar)||f[k])&&<button key={k} disabled={frozen||pending} aria-pressed={tab===k} onClick={()=>show(k)}>{v}</button>)}
        {is3d && <div className="ar-tools">
          {tab==='mesh' && hasBeforeReflection && <label className="ar-tick" title="So sánh mesh gốc trước khi lọc phản chiếu"><input type="checkbox" checked={showBeforeReflection} onChange={e=>setShowBeforeReflection(e.target.checked)}/>Trước lọc phản chiếu</label>}
          <label className="ar-tick"><input type="checkbox" checked={cut} onChange={e=>cutaway(e.target.checked)}/>Cắt trần</label>
          <input type="range" disabled={!cut} aria-label="Độ cao mặt cắt" title={'Độ cao mặt cắt '+level+'%'} min="10" max="100" value={level} onChange={e=>setLevel(Number(e.target.value))}/>
          <button onClick={()=>reset(fit+1)} title="Vừa khung" aria-label="Vừa khung"><Icon name="reset" size={17}/></button>
        </div>}
      </div>}
      {scanError && <p className="ar-warn">Không đọc được biên phòng. {scanError}</p>}
      {is3d && !editing && <RoomPicker guided selection={selection} onSelect={()=>show('mesh')}/>}
      {is3d && pending ? <div className="ar-center" role="status"><span className="spinner"/>Đang tách phòng…</div> :
      is3d?<RoomRepair key={modelUrl} Viewer={Viewer} onEditing={setEditing}
        repairState={selection.repairState} connecting={connecting} guided onContinue={()=>show('edit',true)}
        structure={tab==='mesh'&&!viewingBeforeReflection?structure:null} url={modelUrl} mode={tab}
        floorElevation={dims.floor_elevation_z_m} ceilingElevation={dims.ceiling_elevation_z_m}
        entrance={selection.entrance} cutaway={cut} cutFraction={level/100} fitSignal={fit}/>:
        planning ? !scanError && <RoomPipeline run={r} selection={selection} tab={tab} show={show} getJson={getJson}/>:
        <a className="ar-evidence" href={f[tab]} target="_blank" rel="noreferrer"><img src={f[tab]} alt={views[tab]}/></a>}
      {!editing && is3d && !pending && <>
        <div className="ar-stats">
          <div><small>Biên phòng {room?.index}</small><b>{repaired ? 'Đã sửa · Ước tính' :
            selection.entrance || structure?.boundary_correction?'Ước tính':
            source?.closed?'Đã khép biên':status[r.geometry]||'Chưa rõ'}</b></div>
          <div><small>Diện tích</small><b>{metric(dims.footprint_area_m2,'m²')}</b></div>
          <div><small>Chiều cao</small><b>{metric(dims.room_height_m,'m')}</b></div>
          <div><small>Thể tích</small><b>{metric(dims.room_volume_m3,'m³')}</b></div>
        </div>
        {repaired ? <div className="room-files"><a href={repaired.obj} download="vo-phong-da-sua.obj">Vỏ đã sửa · OBJ ↓</a></div> :
          room && <details className="ar-original"><summary>Tải phòng đã tách</summary><RoomFiles selection={selection}/></details>}
      </>}
      {is3d && room && !dims.room_height_m && <p className="ar-warn">Vỏ hở trần, chiều cao hiển thị lấy theo đỉnh tường.</p>}
      {!editing && !planning && !repaired && !lidar && ((!room && (r.geometry!=='COMPLETE'||!dims.room_height_m))||r.warning)?<div className="ar-warn">
        <Icon name="alert" size={17}/><span>{r.warning || 'Mặt bằng dự kiến dựa trên phần đã quan sát. Hãy đối chiếu các cạnh và chiều cao trước khi thiết kế.'}</span>
      </div>:null}
      {r.used_frames!=null && r.used_frames<r.frame_count && <p className="ar-caption">Đã ghép {r.used_frames}/{r.frame_count} ảnh. Các ảnh còn lại thiếu độ sâu hợp lệ.</p>}
      {rf?.applied && <p className="ar-caption">Lọc phản chiếu: đã loại {(rf.removed_pixels_pre_tsdf ?? rf.removed_pixels ?? 0).toLocaleString('vi-VN')} điểm ảnh · {(rf.removed_triangles_post_tsdf ?? rf.removed_triangles ?? 0).toLocaleString('vi-VN')} tam giác ảo.</p>}
      {rf?.warnings?.length>0 && <div className="ar-warn"><Icon name="alert" size={17}/><span>{rf.warnings.join(' ')}</span></div>}
    </div>
    {!editing && <details className="ar-original"><summary>Thông tin và tệp gốc</summary>
      <p>Mã lượt {r.id} · {r.depth}</p>
      {footprint}
      <div className="ar-files">{Object.entries(r.labels||artifacts).map(([k,v])=>f[k]&&<a key={k} download href={f[k]}>{v}</a>)}</div></details>}
  </>;
}

export default function Studio({Viewer,Icon,getJson,formatTime}){
  const [tab,show]=useState(['boxes','edit'].includes(param.get('step')) && param.has('run') ? param.get('step') : 'mesh');
  const [editing,setEditing]=useState(false);
  const [runs,setRuns]=useState([]);
  const [samples,setSamples]=useState({});
  const [localMapAnything,setLocalMapAnything]=useState(true);
  const id=param.get('run');
  const [sources,setSources]=useState([]);
  const [jobs,setJobs]=useState([]);
  const [run,setRun]=useState(null);
  const [error,setError]=useState('');
  const [sending,setSending]=useState(false);
  const [ready,setReady]=useState(false);
  useEffect(()=>{
    if(id)return;
    Promise.allSettled([
      getJson(api).then(data=>{
        setSamples(data.samples);setRuns(data.runs);
        setLocalMapAnything(data.local_mapanything!==false);
      }),
      getJson('/api/v1/sources').then(data=>setSources(data.sources)),
      getJson('/api/v1/jobs').then(data=>setJobs(data.jobs)),
    ]).then(results=>{
      const failed=results.find(r=>r.status==='rejected');
      if(failed)setError(failed.reason.message);
      setReady(true);
    });
  },[id]);
  useEffect(()=>{
    if(!id)return;
    const controller=new AbortController();
    let timer;
    async function refresh(){
      try{
        const r=await getJson(api+'/'+encodeURIComponent(id),{signal:controller.signal});
        if(controller.signal.aborted)return;
        setRun(r);
        if(!['done','failed'].includes(r.stage))timer=setTimeout(refresh,1500);
      }catch(e){if(e.name!=='AbortError')setError(e.message);}
    }
    refresh();
    return ()=>{controller.abort();clearTimeout(timer);};
  },[id]);
  async function start(body){
    if(sending)return;
    setError('');setSending(true);
    try {
      if(body.get('mode')==='lidar'){
        const r=await getJson('/api/v1/jobs',lidarRequest(body.get('source'),body.get('region')||'full',body.has('reflection_filter')));
        location.assign('/?view=rgbd&job='+encodeURIComponent(r.id));
      }else{
        body.set('reflection_filter', body.has('reflection_filter') ? 'true' : 'false');
        const r=await getJson(api,{method:'POST',body});
        location.assign('/?run='+encodeURIComponent(r.id));
      }
    }catch(e){setError(e.message);setSending(false);}
  }
  const busy=run&&!['done','failed'].includes(run.stage);
  return <Flow Icon={Icon} step={!id?1:run?.stage==='done'&&tab==='edit'?3:2}>
      {error && <p className="ar-warn" role="alert">{error}</p>}
      {!id ? <div className="flow-start">
        <Source samples={samples} sources={sources} start={start} sending={!ready||sending} Icon={Icon} localMapAnything={localMapAnything}/>
        <Recent {...{runs,jobs,sources,samples,Icon,ready,formatTime}}/>
      </div> : <div className="ar-work">
          {run?.stage==='done'?<Result key={run.id} run={run} Viewer={Viewer} Icon={Icon} getJson={getJson}
            tab={tab} show={show} editing={editing} setEditing={setEditing}/>:
          <div className="ar-panel ar-center" aria-live="polite">
            {busy?<><span className="spinner"/><h2>{run.stage==='depth'&&run.depth_done!=null&&run.depth_total?`${stages[run.stage]} (${run.depth_done}/${run.depth_total} ảnh)`:stages[run.stage]+'…'}</h2><p>{run.title}</p><progress max="7" value={1+Object.keys(stages).indexOf(run.stage)}/><p>Có thể mở lại từ lịch sử trong khi máy xử lý.</p></>:
              run?.stage==='failed'?<><Icon name="alert" size={36}/><h2>Chưa dựng được phòng</h2><p role="alert">{run.error}</p></>:
              !error&&<span className="spinner"/>}
          </div>}
        </div>}
    </Flow>;
}
