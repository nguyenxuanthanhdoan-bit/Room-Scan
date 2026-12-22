import React from 'react';
import {recentRooms} from './flow.js';
import './flow.css';

// Optional previews of public ARKitScenes samples only. Never bundle personal scans.
const frames=import.meta.glob([
  '../../outputs/T006/packages/41254400/rgb/frame_000016.png',
  '../../outputs/T006/packages/42446527/rgb/frame_000075.png',
  '../../outputs/T006/packages/42446517/rgb/frame_000119.png',
  '../../outputs/T006/packages/41159538/rgb/frame_000032.png',
  '../../outputs/T006/packages/41159519/rgb/frame_000049.png',
  '../../outputs/T006/packages/41069048/rgb/frame_000075.png',
  '../../outputs/T006/packages/42446540/rgb/frame_000036.png',
],{eager:true,import:'default'});
const photos=Object.fromEntries(Object.entries(frames).map(([path,url])=>[path.split('/').at(-3),url]));

export function Flow({step,Icon,children}){
  return <div className="ar flow">
    <header><div className="ar-wrap flow-nav">
      <a className="brand" href="/"><span className="brand-mark"><Icon name="cube" size={24}/></span>AutoRoDe</a>
      <a href={step===1?'/?view=design':'/'}>{step===1?'Mở thiết kế đã lưu ↗':'← Chọn phòng khác'}</a>
    </div></header>
    <main className="ar-wrap">
      <ol className="flow-steps" aria-label="Các bước dựng phòng">
        {['Chọn dữ liệu','Kiểm tra 3D','Chỉnh mặt bằng','Thiết kế AI'].map((label,i)=>
          <li key={label} aria-current={step===i+1?'step':undefined} className={i+1<step?'finished':''}>
            <span>{i+1<step?<Icon name="check" size={16}/>:i+1}</span>{label}
          </li>)}
      </ol>
      {children}
    </main>
  </div>;
}

function Cover({id,Icon}){
  return photos[id]?<img src={photos[id]} alt=""/>:<span className="flow-empty"><Icon name="cube" size={26}/></span>;
}

export function Gallery({items,selected,choose,Icon}){
  return <div className="flow-gallery" role="group" aria-label="Chọn phòng mẫu">
    {items.map(([id,title])=><button type="button" key={id} aria-pressed={selected===id} onClick={()=>choose(id)}>
      <Cover id={id} Icon={Icon}/><span>{title}</span>
      {selected===id&&<i><Icon name="check" size={16}/></i>}
    </button>)}
  </div>;
}

function hasDraft(row){
  try {
    const saved=JSON.parse(localStorage.getItem('roomscan-repair-v1-'+row.id));
    return saved?.scene===row.source && !!saved?.draft;
  } catch {return false;}
}

export function Recent({runs,jobs,sources,samples,formatTime,Icon,ready}){
  const rows=recentRooms(runs,jobs,sources,samples);
  return <aside className="ar-panel flow-history">
    <h2><Icon name="clock"/>Mở lại phòng</h2>
    <p>Chọn đúng giờ dựng để tiếp tục bản sửa.</p>
    <div className="flow-list">
      {rows.map(row=><a key={row.href} href={row.href}>
        <Cover id={row.source} Icon={Icon}/>
        <div><b>{row.name}</b><small>{row.method} · {formatTime(row.time)}{row.status&&' · '+row.status}</small>
          {hasDraft(row)&&<small className="flow-draft">Có bản sửa trên trình duyệt này</small>}</div>
        <Icon name="chevron" size={17}/>
      </a>)}
      {!rows.length&&<p>{ready?'Các phòng bạn dựng sẽ xuất hiện ở đây.':'Đang đọc lịch sử…'}</p>}
    </div>
    <a className="ar-link" href="/scan/">Thư viện quét ↗</a>
  </aside>;
}
