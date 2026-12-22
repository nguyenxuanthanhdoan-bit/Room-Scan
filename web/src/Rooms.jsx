import React, { useEffect, useMemo, useState } from 'react';
import { PLYLoader } from 'three/addons/loaders/PLYLoader.js';
import { segmentRooms } from './roomSegmentation.js';
import { extractRoomPly } from './roomMesh.js';
import { repairObj, repairSource, savedShell } from './repairGeometry.js';
import { readDraft } from './RoomRepair.jsx';
import './rooms.css';

const areaLabel = room => room.structure.dimensions.footprint_area_m2.toLocaleString('vi-VN',{
  minimumFractionDigits:2,maximumFractionDigits:2,
})+' m²';

export function useRooms(scan,meshUrl,initial=null) {
  const initialRooms = useMemo(()=>segmentRooms(scan),[scan]);
  const [choice,choose] = useState(null);
  const [mesh,setMesh] = useState(null);
  const [crop,setCrop] = useState(null);
  const original = mesh?.meshUrl===meshUrl ? mesh : null;
  const rooms = useMemo(()=>original?.geometry ? segmentRooms(scan,original.geometry) : initialRooms,
    [scan,original,initialRooms]);
  const automatic = rooms.find(r=>!r.narrow) || rooms.find(r=>!r.structure.inferred_entry_width_m);
  const requested = initial ? rooms.find(r=>r.index===initial.index) : automatic;
  const chosen = choice && choice.scan===scan;
  const room = chosen ? rooms.find(r=>r.index===choice.index) : requested;
  const source=useMemo(()=>repairSource(room?.structure || scan),[room,scan]);
  const [revision,refresh]=useState(0);
  const [hidden,setHidden]=useState(null);
  const saved=useMemo(()=>source && readDraft(source),[source,revision]);
  const shell=useMemo(()=>savedShell(source,saved),[source,saved]);
  const repairState={saved,visible:hidden!==source,
    setVisible:show=>setHidden(show?null:source),
    onSaved:()=>{refresh(n=>n+1);setHidden(null);}};
  const [processing,setProcessing]=useState(null);
  const clean = processing && processing.room===room ? processing.enabled :
    initial && !chosen ? initial.clean :
    !!(room?.structure.inferred_entry_width_m || room?.structure.boundary_correction);
  const hasRooms = rooms.length>0;

  // Fetch once per scan. Switching between regions reuses the original PLY.
  useEffect(()=>{
    if (!hasRooms || !meshUrl) return;
    const controller = new AbortController();
    let fullUrl;
    async function load() {
      try {
        const response = await fetch(meshUrl,{signal:controller.signal});
        if (!response.ok) throw new Error('Không tải được mesh của lượt quét.');
        const buffer = await response.arrayBuffer();
        if (controller.signal.aborted) return;
        fullUrl=URL.createObjectURL(new Blob([buffer]));
        const geometry=new PLYLoader().parse(buffer);
        if (geometry.index && !geometry.attributes.normal) geometry.computeVertexNormals();
        setMesh({meshUrl,fullUrl,geometry});
      } catch (error) {
        if (!controller.signal.aborted) setMesh({meshUrl,error:error.message});
      }
    }
    load();
    return ()=>{
      controller.abort();
      if (fullUrl) URL.revokeObjectURL(fullUrl);
      setMesh(null);
    };
  },[hasRooms,meshUrl]);

  useEffect(()=>{
    if (!room || !original?.geometry) return;
    let url;
    try {
      const cleanup=clean ? {} : null;
      const projection={};
      const data = extractRoomPly(original.geometry,room.structure,cleanup,projection);
      url=URL.createObjectURL(new Blob([data],{type:'application/octet-stream'}));
      setCrop({room,url,cleanup,clean,retained:projection.retained});
    } catch (error) {
      setCrop({room,clean,error:'Không tách được mesh. '+error.message});
    }
    return ()=>{
      if (url) URL.revokeObjectURL(url);
      setCrop(null);
    };
  },[room,original,clean]);

  const result = room && crop?.room===room && crop.clean===clean ? crop : null;
  const cleanup = result?.cleanup;
  const files = useMemo(()=>{
    if (!room) return {};
    const record=cleanup ? {...room.structure,mesh_cleanup:cleanup} : room.structure;
    const structure='data:application/json;charset=utf-8,'+encodeURIComponent(JSON.stringify(record,null,2));
    const shell=room.shell ? 'data:text/plain;charset=utf-8,'+encodeURIComponent(repairObj(room.source,room.shell)) : null;
    return {structure,shell};
  },[room,cleanup]);
  const meshFile = room ? result?.url : original?.fullUrl;
  return {
    scan,rooms,room,files,mesh:hasRooms?meshFile:meshUrl,repairState,
    repaired:repairState.visible?shell:null,
    entrance:room?.structure.inferred_entry_width_m ? room.structure.footprint.unknown_gaps[0] : null,
    error:original?.error || result?.error,clean,cleanup,retained:result?.retained,
    missing:!chosen && initial?.index>0 && !requested,
    setClean:enabled=>setProcessing({room,enabled}),
    select:next=>choose({scan,index:next?.index}),
  };
}

export function RoomPicker({selection,onSelect,guided=false}) {
  const {room,rooms,scan,error} = selection;
  if (!rooms.length) {
    return !guided && !selection.repaired && scan?.status==='PARTIAL' && !scan.footprint?.is_closed ?
      <p className="rooms-hint">Chưa tìm thấy phòng có biên kín. Đang hiển thị toàn cảnh.</p> : null;
  }
  const segments = scan.footprint.segments.filter(s=>s.kind==='observed_wall');
  const points = [...segments.flatMap(s=>[s.start_xy,s.end_xy]),...rooms.flatMap(r=>r.structure.footprint.vertices_xy)];
  const xs = points.map(p=>p[0]), ys = points.map(p=>-p[1]);
  const x=Math.min(...xs), y=Math.min(...ys);
  const width=Math.max(...xs)-x, height=Math.max(...ys)-y, padding=Math.max(width,height)*0.09;
  function pick(next) {
    if (next===room) return;
    selection.select(next);
    onSelect();
  }
  return <section className="rooms" aria-label="Tách phòng tự động">
    <svg viewBox={[x-padding,y-padding,width+padding*2,height+padding*2].join(' ')} aria-label="Chọn phòng trên mặt bằng">
      {rooms.map(r=><polygon key={r.index} className={r===room?'selected':''}
        points={r.structure.footprint.vertices_xy.map(([a,b])=>a+','+(-b)).join(' ')}
        onClick={()=>pick(r)}><title>Phòng {r.index} · {areaLabel(r)}</title></polygon>)}
      {segments.map((s,i)=><line key={i} x1={s.start_xy[0]} y1={-s.start_xy[1]} x2={s.end_xy[0]} y2={-s.end_xy[1]}/>)}
    </svg>
    <div className="rooms-body">
      <h3>Tách phòng tự động</h3>
      <div className="rooms-options">
        <button aria-pressed={!room} onClick={()=>pick(null)}>Toàn cảnh</button>
        {rooms.map(r=><button key={r.index} aria-pressed={r===room} onClick={()=>pick(r)}>
          {r.narrow?'Vùng hẹp':'Phòng'} {r.index} · {areaLabel(r)}
        </button>)}
      </div>
      {guided && room && selection.clean && <p>Đang hiển thị bản hậu kỳ với các phần bù ước tính.</p>}
      <details open={!guided}>
      <summary>Nâng cao · Biên và hậu kỳ</summary>
      <p>{room ? 'Biên suy ra từ '+room.structure.walls.length+' tường · '+
        (room.structure.dimensions.room_height_m?'Đã thấy sàn và trần':'Chưa xác định được trần') :
        'Chọn vùng tô màu để xem riêng từng phòng.'}</p>
      {room?.structure.inferred_entry_width_m ? <p>Giữ lối mở ước tính {room.structure.inferred_entry_width_m.toLocaleString('vi-VN',{maximumFractionDigits:2})} m sát góc phòng.</p> :
        room?.structure.open_edges.length>0 && <p>Giữ {room.structure.open_edges.length} khoảng hở trên vách chung.</p>}
      {room?.structure.boundary_correction &&
        <p>Đã bỏ đường cắt xiên và chọn tường có nhiều điểm quét hơn. Kiểm tra biên ước tính bằng chế độ Toàn cảnh.</p>}
      {room && <label className="rooms-clean"><input type="checkbox" checked={selection.clean}
        onChange={e=>selection.setClean(e.target.checked)}/>Hậu kỳ mesh</label>}
      {selection.cleanup && <p>Đã lọc mảnh rời và vá {selection.cleanup.small_holes_filled} lỗ nhỏ.
        {selection.cleanup.floor_backing_z_m!=null && (selection.cleanup.wall_backings.length
          ? ' Phần sàn và tường bù được ước tính.' : ' Phần sàn bù được ước tính.')}</p>}
      </details>
      {error && <p role="alert">{error}</p>}
    </div>
  </section>;
}

export function RoomFiles({selection}) {
  const {room,mesh,files} = selection;
  const name = room.structure.run_id;
  return <div className="room-files">
    {mesh && <a href={mesh} download={name+(selection.clean?'-clean':'')+'.ply'}>{selection.clean?'Mesh hậu kỳ':'Mesh có màu'} · PLY ↓</a>}
    {files.shell && <a href={files.shell} download={name+'.obj'}>Vỏ phòng · OBJ ↓</a>}
    <a href={files.structure} download={name+'.json'}>Biên phòng · JSON ↓</a>
  </div>;
}
