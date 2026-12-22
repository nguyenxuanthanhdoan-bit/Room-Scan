import React, { useState } from 'react';
import {resizePlan} from './designScope.js';

const objects = {structure:'Cột / góc khuyết', bed:'Giường', table:'Bàn', desk:'Bàn làm việc', chair:'Ghế', sofa:'Sofa', wardrobe:'Tủ quần áo', cabinet:'Tủ', shelf:'Kệ', tv:'TV', refrigerator:'Tủ lạnh', other:'Vật cản khác'};
const walls = {north:'Trên', east:'Phải', south:'Dưới', west:'Trái'};
Object.assign(objects,{sink:'Lavabo',toilet:'Bồn cầu',bathtub:'Bồn tắm'});
export const label = item => ({door:item.hinge==='none'?'Lối mở':'Cửa đi', window:'Cửa sổ', ...objects})[item.kind] || item.kind || item.id;
const horizontal = o => ['north','south'].includes(o.wall);
const initial = run => run.room?.scene || {id:run.scene_id || run.id, title:run.title, width_mm:'', depth_mm:'',height_mm:'',openings:[],obstacles:[]};
const key = run => 'autorode-edit-v2-' + run.id;

function restore(run) {
  try {
    const saved=JSON.parse(sessionStorage.getItem(key(run)));
    if (saved?.origin===JSON.stringify(initial(run))) return saved.scene;
  } catch { /* Storage may be disabled. */ }
  return initial(run);
}

export function Plan({scene:s, selected, select=()=>{}}) {
  const w = s.width_mm, h = s.depth_mm;
  if (!w || !h) return <div className="ar-center">Nhập chiều rộng và chiều sâu để tạo mặt bằng.</div>;
  const unit = Math.max(w,h) / 100;
  const pad = unit * 11;
  const font = unit * 3.4;
  return <svg className="ar-plan" viewBox={[-pad, -pad, w + 2*pad, h + 2*pad].join(' ')} role="img" aria-label="Sơ đồ phòng. Gốc tọa độ ở góc trái dưới.">
    <defs><pattern id="grid" width={500} height={500} patternUnits="userSpaceOnUse"><path d="M0 500V0H500" stroke="#dce7e5" strokeWidth={unit*.35} fill="none"/></pattern></defs>
    <polygon points={(s.footprint_mm || [[0,0],[w,0],[w,h],[0,h]]).map(([x,y])=>[x,h-y].join(',')).join(' ')}
      fill="url(#grid)" stroke="#264b50" strokeWidth={unit*1.6}/>
    <g fill="#326863" fontSize={font} textAnchor="middle">
      <text x={w/2} y={-unit*4}>{w} mm</text>
      <text transform={'translate('+(-unit*4)+' '+h/2+') rotate(-90)'}>{h} mm</text>
    </g>
    {s.obstacles.map(o => <g key={o.id} onClick={()=>select(o.id)} style={{cursor:'pointer'}}>
      <title>{label(o)} · {o.width_mm} × {o.depth_mm} mm</title>
      <rect x={o.x_mm} y={h-o.y_mm-o.depth_mm} width={o.width_mm} height={o.depth_mm}
        fill={o.kind==='structure'?'#afbec3':'#d6eae5'} stroke={selected===o.id?'#de6c29':'#508579'} strokeWidth={unit*.65}/>
      <text x={o.x_mm+o.width_mm/2} y={h-o.y_mm-o.depth_mm/2} dy=".35em" fontSize={Math.min(font,o.width_mm*1.5/label(o).length,o.depth_mm*.7)} textAnchor="middle" fill="#255e57">{label(o)}</text>
    </g>)}
    {s.openings.map(o=>{
      const x = horizontal(o) ? o.offset_mm : (o.wall==='west'?0:w);
      const y = horizontal(o) ? (o.wall==='north'?0:h) : h-o.offset_mm;
      return <line key={o.id} x1={x} y1={y} x2={x+(horizontal(o)?o.width_mm:0)} y2={y-(horizontal(o)?0:o.width_mm)}
        stroke={selected===o.id?'#e77730':o.kind==='door'?'#11987e':'#4999e0'} strokeWidth={unit*2.3} style={{cursor:'pointer'}} onClick={()=>select(o.id)}><title>{label(o)}</title></line>;
    })}
  </svg>;
}

function Field({title,field,data,change,min=0,max=20000}) {
  return <label>{title}<input required min={min} max={max} type="number" value={data[field] ?? ''}
    onChange={e=>change({[field]:e.target.value===''?'':Number(e.target.value)})}/></label>;
}
function check(s) {
  if (![s.width_mm,s.depth_mm].every(n=>Number.isInteger(n)&&n>=800&&n<=20000) || !Number.isInteger(s.height_mm) || s.height_mm<2000 || s.height_mm>6000)
    return 'Nhập chiều rộng và sâu từ 800 đến 20.000 mm, chiều cao từ 2.000 đến 6.000 mm.';
  const valid = n => Number.isInteger(n) && n>=0;
  for (const o of s.openings) {
    if (![o.offset_mm,o.width_mm,o.sill_mm,o.height_mm].every(valid) || !o.width_mm || !o.height_mm || o.offset_mm+o.width_mm>(horizontal(o)?s.width_mm:s.depth_mm) || o.sill_mm+o.height_mm>s.height_mm)
      return 'Kiểm tra kích thước và vị trí của '+o.id+' trên tường.';
  }
  for (const o of s.obstacles) {
    if (![o.x_mm,o.y_mm,o.width_mm,o.depth_mm].every(valid) || !o.width_mm || !o.depth_mm || o.x_mm+o.width_mm>s.width_mm || o.y_mm+o.depth_mm>s.depth_mm)
      return 'Kiểm tra kích thước và vị trí của '+o.id+' trong phòng.';
  }
  if (s.obstacles.length>32) return 'Trình bố trí hỗ trợ tối đa 32 vật cản.';
  return '';
}

export default function RoomEditor({run,getJson}) {
  const [s,setScene] = useState(()=>restore(run));
  const [selected,select] = useState('');
  const [approved,approve] = useState(false);
  const [busy,setBusy] = useState(false);
  const [error,setError] = useState('');
  const items = [...s.openings,...s.obstacles];
  const item = items.find(x=>x.id===selected);
  const group = s.openings.includes(item)?'openings':'obstacles';
  const issue = check(s);
  const scene = {...s,obstacles:s.obstacles.map(({id,kind,x_mm,y_mm,width_mm,depth_mm,height_mm,elevation_mm})=>
    ({id,kind,x_mm,y_mm,width_mm,depth_mm,height_mm,elevation_mm}))};
  const drawing = JSON.stringify({scene,layout:{placements:[]}});
  function update(patch){
    const next = resizePlan(s,patch,initial(run));
    setScene(next); approve(false); setError('');
    try { sessionStorage.setItem(key(run),JSON.stringify({origin:JSON.stringify(initial(run)),scene:next})); }
    catch { setError('Không lưu được bản nháp trong thẻ này. Hãy tải JSON để giữ thay đổi.'); }
  }
  function edit(patch){
    update({[group]:s[group].map(x=>x!==item?x:{...x,...patch})});
  }
  function add(kind){
    const id = kind+'_'+crypto.randomUUID().slice(0,6);
    if(kind==='door'||kind==='window'){
      update({openings:[...s.openings,{id,kind,wall:'south',offset_mm:200,width_mm:850,height_mm:kind==='door'?2050:1100,sill_mm:kind==='door'?0:850,hinge:'start'}]});
    }else{
      update({obstacles:[...s.obstacles,{id,kind,x_mm:0,y_mm:0,width_mm:500,depth_mm:500}]});
    }
    select(id);
  }
  async function transfer(){
    if(issue||busy||!approved) return;
    setBusy(true); setError('');
    try {
      const data = new FormData();
      data.set('file',new Blob([drawing],{type:'application/json'}),'scene.json');
      const imported=await getJson('/api/import-json',{method:'POST', body:data});
      if(imported.scene?.id!==s.id || JSON.stringify(imported.scene.footprint_mm??null)!==JSON.stringify(s.footprint_mm??null))
        throw new Error('Mã phòng hoặc biên sau khi nhập chưa khớp. Kiểm tra phiên bản FormaCAD.');
      location.assign('/?view=design');
    }catch(e){setError(e.message);setBusy(false);}
  }
  return <div className="ar-editor">
    <section><Plan scene={s} selected={selected} select={select}/>
      <p className="ar-caption">Gốc X, Y ở góc trái dưới · Lưới 0,5 m · Chọn cửa hoặc đồ đạc để sửa</p>
      <div className="ar-legend"><span>Cửa đi</span><span>Cửa sổ</span><span>Vật cản</span></div>
      {!issue && <a className="ar-link" href={'data:application/json;charset=utf-8,'+encodeURIComponent(drawing)} download={'room-'+run.id+'.json'}>Tải mặt bằng đã sửa · JSON ↓</a>}
    </section>
    <section className="ar-edit-panel">
      <div className="ar-row"><h3>Phòng (mm)</h3><button className="ar-link" onClick={()=>{update(initial(run));select('');}}>Đặt lại</button></div>
      <div className="ar-fields">
        <Field field="width_mm" title="Rộng" min={800} data={s} change={update}/>
        <Field field="depth_mm" title="Sâu" min={800} data={s} change={update}/>
        <Field field="height_mm" title="Cao" min={2000} max={6000} data={s} change={update}/>
      </div>
      <label>Cửa và vật cản ({items.length})<select value={selected} onChange={e=>select(e.target.value)}>
        <option value="">Chọn để hiệu chỉnh</option>
        {items.map(o=><option value={o.id} key={o.id}>{label(o)} · {o.id}</option>)}
      </select></label>
      <div className="ar-actions">{[['door','Cửa đi'],['window','Cửa sổ'],['structure','Vật cản']].map(([k,v])=><button key={k} onClick={()=>add(k)}>+ {v}</button>)}</div>
      {item && <div className="ar-item">
        <div className="ar-row"><b>{label(item)}</b><button className="ar-link" onClick={()=>{update({[group]:s[group].filter(x=>x!==item)});select('');}}>Xóa</button></div>
        {group==='openings'?<>
          <div className="ar-fields">
            <label>Tường<select value={item.wall} onChange={e=>edit({wall:e.target.value})}>{Object.entries(walls).map(([k,v])=><option key={k} value={k}>{v}</option>)}</select></label>
            <Field title={horizontal(item)?'Từ trái':'Từ dưới'} field="offset_mm" data={item} change={edit}/>
            <Field title="Rộng" field="width_mm" min={1} data={item} change={edit}/>
            <Field title="Cao" field="height_mm" min={1} data={item} change={edit}/>
            <Field title="Bệ cửa" field="sill_mm" data={item} change={edit}/>
            {item.kind==='door' && <label>Bản lề<select value={item.hinge||'start'} onChange={e=>edit({hinge:e.target.value})}><option value="none">Lối mở</option><option value="start">Đầu</option><option value="end">Cuối</option></select></label>}
          </div>
        </>:<>
          <label>Loại<select value={item.kind || 'other'} onChange={e=>edit({kind:e.target.value})}>
            {Object.entries({...objects,...(item.kind?{[item.kind]:label(item)}:{})}).map(([k,v])=><option key={k} value={k}>{v}</option>)}
          </select></label>
          <div className="ar-fields">{[['x_mm','X'],['y_mm','Y'],['width_mm','Rộng'],['depth_mm','Sâu']].map(([k,v])=><Field key={k} title={v} field={k} data={item} change={edit}/>)}</div>
        </>}
      </div>}
      <p className="ar-caption">Đồ giữ lại sẽ chiếm chỗ cố định. Xóa đồ bạn muốn AI thay thế. Bản sửa lưu trong thẻ này, không sửa mesh gốc.</p>
      {(issue||error) && <p role="alert" className="ar-warn">{issue||error}</p>}
      <label className="ar-tick"><input type="checkbox" disabled={!!issue} checked={approved} onChange={e=>approve(e.target.checked)}/>Đã kiểm tra kích thước và đồng ý thay thiết kế đang mở.</label>
      <a className="ar-link" href="/api/export-json" download>Lưu thiết kế hiện tại trước khi thay</a>
      <button className="ar-primary" disabled={!approved || !!issue || busy} onClick={transfer}>{busy?'Đang chuyển…':'Sang thiết kế AI →'}</button>
    </section>
  </div>;
}
