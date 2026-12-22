import React, { useEffect, useMemo, useRef, useState } from 'react';
import RepairPlan from './RepairPlan.jsx';
import { bendPoint, buildRepair, initialRepair, repairObj, repairSource } from './repairGeometry.js';
import './repair.css';

const format = n => n.toLocaleString('vi-VN',{maximumFractionDigits:2});
const keyFor = id => 'roomscan-repair-v1-'+id;

export function readDraft(source) {
  try {
    const saved = JSON.parse(localStorage.getItem(keyFor(source.id)));
    if (saved && saved.scene === source.scene && buildRepair(source,saved.draft).surfaces?.length)
      return saved.draft;
  } catch { /* A missing or unreadable browser draft can be recreated from the scan. */ }
  return null;
}

function download(name, content) {
  const url = URL.createObjectURL(new Blob([content],{type:'application/octet-stream'}));
  const link = document.createElement('a');
  link.href = url;
  link.download = name;
  link.click();
  setTimeout(()=>URL.revokeObjectURL(url),10000);
}

function GapControls({source,draft,change,selected,select}) {
  const gap = source.gaps[selected];
  const patch = draft.patches[gap.gap_id];
  function setPatch(value) {
    const patches = {...draft.patches};
    if (value) patches[gap.gap_id] = value;
    else delete patches[gap.gap_id];
    change({patches});
  }
  return <>
    <label>Khoảng hở · đã nối {Object.keys(draft.patches).length}/{source.gaps.length}
      <select value={selected} onChange={e=>select(Number(e.target.value))}>
        {source.gaps.map((g,i)=><option key={g.gap_id} value={i}>
          Đoạn {i+1} · {format(g.span_m)} m{draft.patches[g.gap_id]?' · Đã nối':''}
        </option>)}
      </select>
    </label>
    <div className="rp-actions">
      <button aria-pressed={patch==='straight'} onClick={()=>setPatch('straight')}>Nối thẳng</button>
      <button aria-pressed={Array.isArray(patch)} onClick={()=>setPatch(bendPoint(gap))}>Nối qua góc</button>
      <button disabled={!patch} onClick={()=>setPatch(null)}>Bỏ nối</button>
    </div>
    <p>{Array.isArray(patch)?'Kéo chấm xanh để chỉnh góc tường.':'Chọn nét đứt trên hình để nối tường. Để hở nếu đây là cửa hoặc lối đi.'}</p>
  </>;
}

function ShellControls({source,draft,change,selected,select}) {
  const ring = draft.outline;
  const a = ring[selected], b = ring[(selected+1)%ring.length];
  const open = draft.openEdges.includes(selected);
  function insert() {
    const outline = [...ring];
    outline.splice(selected+1,0,[(a[0]+b[0])/2,(a[1]+b[1])/2]);
    const openEdges = draft.openEdges.map(i=>i>selected?i+1:i);
    if (open) openEdges.push(selected+1);
    change({outline,openEdges});
    select(selected+1);
  }
  function remove() {
    const previous = (selected+ring.length-1)%ring.length;
    const keep = new Set(draft.openEdges);
    if (open) keep.add(previous);
    keep.delete(selected);
    const openEdges = [...keep].map(i=>i>selected?i-1:i);
    change({outline:ring.filter((_,i)=>i!==selected),openEdges});
    select(0);
  }
  return <>
    <p>{source.closed?'Theo đường biên đã khép.':'Biên ước tính từ vùng sàn đã quét.'} Kéo chấm xanh để chỉnh góc.</p>
    <div className="rp-checks">
      {[['floor','Sàn'],['walls','Tường'],['ceiling','Trần']].map(([field,label])=>
        <label key={field}><input type="checkbox" checked={draft[field]} onChange={e=>change({[field]:e.target.checked})}/>{label}</label>)}
    </div>
    {!draft.walls && Object.keys(draft.patches).length>0 &&
      <label className="rp-check"><input type="checkbox" checked={!!draft.keepPatches}
        onChange={e=>change({keepPatches:e.target.checked})}/>Giữ các đoạn tường đã vá</label>}
    <select aria-label="Chọn cạnh" value={selected} onChange={e=>select(Number(e.target.value))}>
      {ring.map((p,i)=>{
        const next = ring[(i+1)%ring.length];
        return <option key={i} value={i}>Cạnh {i+1} · {format(Math.hypot(next[0]-p[0],next[1]-p[1]))} m</option>;
      })}
    </select>
    <div className="rp-actions">
      <button onClick={insert}>Thêm góc</button>
      <button onClick={remove} disabled={ring.length<=3}>Xóa góc</button>
    </div>
    {draft.walls && <label className="rp-check"><input type="checkbox" checked={open}
      onChange={()=>change({openEdges:open?draft.openEdges.filter(i=>i!==selected):[...draft.openEdges,selected]})}/>
      Để hở cạnh {selected+1}</label>}
  </>;
}

export default function RoomRepair({Viewer,structure,onEditing,repairState,onContinue,connecting,guided,...props}) {
  const [failure,setFailure] = useState('');
  const {saved,visible,setVisible,onSaved}=repairState;
  const [draft,setDraft] = useState(null);
  const [undo,setUndo] = useState([]);
  const [selected,select] = useState(0);
  const [preview,setPreview] = useState(false);
  const [showScan,setShowScan] = useState(true);
  const exportRef = useRef(null);
  const source = useMemo(()=>repairSource(structure),[structure]);
  const current = draft || saved;
  const model = useMemo(()=>source && current ? buildRepair(source,current) : null,[source,current]);
  const valid = !!model?.surfaces?.length;
  const active = valid && (draft || visible) ? model : null;
  const editing = !!draft;
  useEffect(()=>{
    onEditing?.(editing);
    return ()=>onEditing?.(false);
  },[editing,onEditing]);
  const shell = current?.mode==='shell';
  const controls = {source,draft,change,selected,select};

  function change(patch,continuous=false) {
    if (!continuous) setUndo(previous=>[...previous.slice(-39),draft]);
    setDraft({...draft,...patch});
    setFailure('');
  }
  function move(index,p,continuous) {
    if (shell) {
      change({outline:draft.outline.map((v,i)=>i===index?p:v)},continuous);
    } else {
      const gap = source.gaps[index];
      change({patches:{...draft.patches,[gap.gap_id]:p}},continuous);
    }
  }
  function finish() {
    setDraft(null);
    setUndo([]);
    setShowScan(true);
    setPreview(false);
    select(0);
    setFailure('');
  }
  function save(value,proceed=false) {
    try {
      if (value) localStorage.setItem(keyFor(source.id),JSON.stringify({scene:source.scene,draft:value}));
      else localStorage.removeItem(keyFor(source.id));
      onSaved();
      finish();
    } catch {
      setFailure('Trình duyệt không lưu được bản sửa. Bạn có thể tải file về máy.');
      return;
    }
    if (proceed) onContinue();
  }
  function exportFile(kind) {
    try {
      let content;
      if (kind==='ply') {
        if (!exportRef.current) throw new Error('Hãy đợi mesh gốc tải xong trước khi ghép.');
        content = exportRef.current();
      } else if (kind==='obj') {
        content = repairObj(source,model);
      } else {
        const heightSource = Number(current.height)===source.height
          ? (source.measured?'observed':'wall_top_estimate') : 'manual';
        content = JSON.stringify({
          version:1, scene_id:source.scene, run_id:source.id, status:'PROPOSED',
          unit:'m', up_axis:'Z', floor_z_m:source.floor, height_m:model.height,
          height_source:heightSource, proposed_area_m2:model.area,
          method:current.mode, outline_xy:shell?current.outline:undefined,
          open_edges:shell?current.openEdges:undefined,
          vertices:model.vertices, surfaces:model.surfaces, index_base:0,
        },null,2);
      }
      download(source.scene+'-'+source.id+'-proposed.'+kind,content);
      setFailure('');
    } catch (e) { setFailure(e.message); }
  }

  return <div className="rp">
    {source && <div className="rp-toolbar">
      {editing ? <>
        <div className="rp-switch">
          <button aria-pressed={!preview} onClick={()=>setPreview(false)}>Mặt bằng</button>
          <button aria-pressed={preview} onClick={()=>setPreview(true)}>Xem 3D</button>
        </div>
        {preview && valid && <label className="rp-check"><input type="checkbox" checked={showScan}
          onChange={e=>setShowScan(e.target.checked)}/>Hiện mesh gốc</label>}
        <div className="rp-actions">
          <button disabled={!undo.length} onClick={()=>{
            setDraft(undo.at(-1)); setUndo(undo.slice(0,-1)); select(0); setFailure('');
          }}>↶ Hoàn tác</button>
          <button onClick={finish}>Hủy</button>
        </div>
      </> : <>
        <span>{saved ? 'Bản sửa đã lưu trên trình duyệt' :
          [source.gaps.length>0 && source.gaps.length+' khoảng hở',!source.measured && 'Chưa thấy trần'].filter(Boolean).join(' · ') || 'Đã có biên phòng'}</span>
        <div className="rp-actions">
          {saved && <button onClick={()=>setVisible(!visible)}>{visible?'Xem bản gốc':'Xem bản sửa'}</button>}
          <button disabled={connecting} className={shell || (guided && (source.closed || source.outline.length<3))?'':'rp-primary'} onClick={()=>{
            const next=saved||initialRepair(source);
            setDraft(guided && !source.closed && next.outline.length>=3 ? {...next,mode:'shell'} : next);
          }}>Sửa phần thiếu</button>
          {shell && onContinue && <button className="rp-primary" disabled={connecting}
            onClick={onContinue}>{connecting?'Đang chuyển…':'Tiếp tục với biên đã lưu →'}</button>}
        </div>
      </>}
    </div>}
    {!source && structure?.status==='PARTIAL' && <p className="rp-error">Cần thêm dữ liệu về sàn và biên tường để sửa phần thiếu.</p>}
    <div className={editing?'rp-work editing':'rp-work'}>
      <div className="rp-view">
        <div className={editing && !preview?'rp-underlay':''}>
          <Viewer {...props} exportRef={exportRef} repair={active} showScan={showScan}
            fitSignal={[props.fitSignal,preview,editing,showScan,visible].join('-')}/>
        </div>
        {editing && !preview && <RepairPlan {...controls} move={move} invalid={!!model.error}/>}
      </div>
      {editing && <section className="rp-controls">
        <div className="rp-switch">
          <button disabled={!source.gaps.length} aria-pressed={!shell} onClick={()=>{
            if(shell){change({mode:'gaps'});select(0);}
          }}>Vá tường</button>
          <button disabled={source.outline.length<3} aria-pressed={shell} onClick={()=>{
            if(!shell){change({mode:'shell'});select(0);}
          }}>Dựng vỏ phòng</button>
        </div>
        {shell ? <ShellControls {...controls}/> : <GapControls {...controls}/>}
        {!!source.gaps.length && source.outline.length>=3 && (shell ?
          <p>Biên kín dùng được ngay khi lưu. Không cần nối từng khoảng hở của bản quét.</p> :
          <p>Số đoạn đã nối chỉ tính cho bản quét gốc. {saved?.mode==='shell'
            ? 'Biên đã lưu vẫn còn. Quay lại Dựng vỏ phòng để dùng biên đó.'
            : 'Nếu đã vẽ biên, quay lại Dựng vỏ phòng để lưu và đi tiếp.'}</p>)}
        <div className="rp-height">
          <label>Chiều cao (m)<input type="number" min="0.1" max="20" step="any" value={draft.height}
            onChange={e=>change({height:e.target.value})}/></label>
          <p>{Number(draft.height)!==source.height?'Bạn nhập':source.measured?'Từ lượt quét':'Ước tính từ đỉnh tường'}</p>
        </div>
        {model.error ? <p role="alert" className="rp-error">{model.error}</p> :
          shell && <p>Diện tích theo biên <strong>{format(model.area)} m²</strong></p>}
        {preview && shell && draft.ceiling && props.cutaway &&
          <p>Tắt tùy chọn cắt trần phía trên để xem cả trần.</p>}
        {shell && onContinue && <button className="rp-primary" disabled={!valid || connecting}
          onClick={()=>save(draft,true)}>Lưu và tiếp tục →</button>}
        {!shell && !valid && source.outline.length>=3 ?
          <button className="rp-primary" onClick={()=>{change({mode:'shell'});select(0);}}>Chuyển sang dựng vỏ phòng →</button> :
          <button className={shell && onContinue?'':'rp-primary'} disabled={!valid || connecting}
            onClick={()=>save(draft)}>{!shell && saved?.mode==='shell'?'Thay vỏ đã lưu bằng các đoạn vá':'Lưu bản sửa'}</button>}
        {saved && <button className="rp-remove" onClick={()=>save(null)}>Gỡ bản sửa đã lưu</button>}
      </section>}
    </div>
    {editing && <div className="rp-bottom">
      <p>{!shell ? 'Chỉ các đoạn đã nối được thêm vào mesh.' :
        draft.walls ? 'Tường theo biên thay thế các đoạn vá trong bản xem và file tải.' :
        draft.keepPatches ? 'Giữ tường đã vá cùng các bề mặt đã chọn.' : 'Chỉ ghép các bề mặt đã chọn.'}</p>
      <div className="rp-actions">
        <button disabled={!valid} onClick={()=>exportFile('ply')}>PLY đã ghép ↓</button>
        <button disabled={!valid} onClick={()=>exportFile('obj')}>OBJ bổ sung ↓</button>
        <button disabled={!valid} onClick={()=>exportFile('json')}>JSON ↓</button>
      </div>
    </div>}
    {!editing && active && <div className="rp-bottom">
      <span>Ước tính theo bản sửa</span>
      <strong>{active.area && format(active.area)+' m² · '}Cao {format(active.height)} m
        {active.area && ' · '+format(active.area*active.height)+' m³'}</strong>
      <span>{shell?'Biên dùng cho bước hiệu chỉnh':'Các đoạn vá chưa thay thế biên phòng'}</span>
    </div>}
    {failure && <p className="rp-error" role="alert">{failure}</p>}
  </div>;
}
