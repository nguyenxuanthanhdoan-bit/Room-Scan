import React, { useEffect, useRef, useState } from 'react';
import { createRoot } from 'react-dom/client';
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { PLYLoader } from 'three/addons/loaders/PLYLoader.js';
import { OBJLoader } from 'three/addons/loaders/OBJLoader.js';
import './styles.css';
import Studio, {RoomResult} from './Studio.jsx';
import {Flow} from './Flow.jsx';
import {lidarRequest} from './flow.js';
import RoomRepair from './RoomRepair.jsx';
import { RoomFiles, RoomPicker, useRooms } from './Rooms.jsx';
import { combinedPly, renderRepair } from './repairMesh.js';

const STAGES = [
  ['VALIDATING', 'Kiểm tra dữ liệu'],
  ['RECONSTRUCTING', 'Dựng bề mặt 3D'],
  ['EXTRACTING_STRUCTURE', 'Nhận diện cấu trúc'],
  ['EXPORTING', 'Chuẩn bị kết quả'],
];
const STATE_LABEL = { QUEUED: 'Đang chờ xử lý', RUNNING: 'Đang dựng mô hình', SUCCEEDED: 'Xử lý hoàn tất', FAILED: 'Xử lý chưa thành công' };
const GEOMETRY = { COMPLETE: ['Đủ cấu trúc trong vùng quét', 'complete'], PARTIAL: ['Cấu trúc còn thiếu', 'partial'], INSUFFICIENT_EVIDENCE: ['Chưa đủ dữ liệu cấu trúc', 'insufficient'] };
const ARTIFACT_NAMES = { mesh_ply: 'Mesh có màu · PLY', mesh_before_reflection_ply: 'Mesh trước lọc phản chiếu · PLY', room_shell_obj: 'Vỏ phòng · OBJ', room_structure: 'Cấu trúc phòng · JSON', result_manifest: 'Hồ sơ kết quả · JSON', mesh_manifest: 'Hồ sơ mesh · JSON', reflection_report: 'Báo cáo lọc phản chiếu · JSON', validator_report: 'Kiểm tra dữ liệu · JSON', preview_structure: 'Ảnh cấu trúc', preview_roi: 'Ảnh vùng xử lý', preview_mesh: 'Ảnh mesh' };
const number = new Intl.NumberFormat('vi-VN', { maximumFractionDigits: 2 });

function Icon({ name, size = 20, ...props }) {
  const paths = {
    cube: <><path d="m12 2 9 5v10l-9 5-9-5V7z"/><path d="m3 7 9 5 9-5M12 12v10M7.5 4.5l9 5"/></>,
    scan: <><path d="M8 3H3v5m13-5h5v5M3 16v5h5m13-5v5h-5M7 12h10"/><path d="m9 8-2 4 2 4m6-8 2 4-2 4"/></>,
    reset: <><path d="M3 9V3m0 6h6"/><path d="M3.6 9A9 9 0 1 1 3 14"/></>,
    down: <><path d="M12 3v12m-5-5 5 5 5-5M4 16v5h16v-5"/></>,
    check: <path d="m5 12 4 4L19 6"/>,
    clock: <><circle cx="12" cy="12" r="9"/><path d="M12 7v5l3 2"/></>,
    alert: <><path d="m12 3 10 18H2zM12 9v4m0 3v.5"/></>,
    chevron: <path d="m7 10 5 5 5-5"/>,
    play: <path d="m9 5 11 7-11 7z"/>,
    folder: <><path d="M3 7a2 2 0 0 1 2-2h4l2 2h8a2 2 0 0 1 2 2v8a2 2 0 0 1-2 2H5a2 2 0 0 1-2-2z"/></>,
  };
  return <svg width={size} height={size} viewBox="0 0 24 24" fill="none" stroke="currentColor" strokeWidth="1.65" strokeLinecap="round" strokeLinejoin="round" aria-hidden="true" {...props}>{paths[name] || paths.cube}</svg>;
}

async function getJson(url, options = {}) {
  const response = await fetch(url, options);
  const data = await response.json().catch(() => null);
  if (!response.ok) {
    const detail = data?.detail;
    throw new Error(typeof detail === 'string' ? detail : detail?.[0]?.msg || detail?.message || data?.error?.message || data?.message || `Yêu cầu chưa thành công (${response.status}).`);
  }
  if (data === null) throw new Error('Máy chủ trả về dữ liệu không hợp lệ.');
  return data;
}

function initialJob() {
  if (integrated && query.has('advanced') && !query.has('job')) return '';
  const id = new URLSearchParams(location.search).get('job') || localStorage.getItem('roomscan-job') || '';
  return /^[a-zA-Z0-9_-]{1,100}$/.test(id) ? id : '';
}
function formatTime(value) {
  const date = new Date(value);
  return Number.isNaN(date.getTime()) ? '' : new Intl.DateTimeFormat('vi-VN', { hour: '2-digit', minute: '2-digit', day: '2-digit', month: '2-digit' }).format(date);
}

function Viewer({ url, mode, floorElevation, ceilingElevation, cutaway, cutFraction, fitSignal, onInspect,
                  repair, showScan = true, exportRef, entrance }) {
  const host = useRef(null);
  const resetRef = useRef(null);
  const clippingRef = useRef(null);
  const cutawayRef = useRef();
  const overlayRef = useRef(null);
  const repairRef = useRef();
  repairRef.current = { repair, showScan };
  cutawayRef.current = [cutaway,cutFraction];
  const [loading, setLoading] = useState(false);
  const [error, setError] = useState('');
  const [geometryInfo, setGeometryInfo] = useState('');
  useEffect(() => { clippingRef.current?.(cutaway,cutFraction); }, [cutaway,cutFraction]);
  useEffect(() => { overlayRef.current?.(); }, [repair,showScan]);
  useEffect(() => { resetRef.current?.(); }, [fitSignal]);
  useEffect(() => {
    if (!host.current || !url) { setLoading(false); setError(''); setGeometryInfo(''); return; }
    let disposed = false, frame, renderer, controls, observer;
    const controller = new AbortController();
    const scene = new THREE.Scene();
    scene.background = new THREE.Color('#edf2f4');
    setLoading(true); setError(''); setGeometryInfo('');
    try {
      renderer = new THREE.WebGLRenderer({ antialias: true });
      renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
      renderer.outputColorSpace = THREE.SRGBColorSpace;
      renderer.localClippingEnabled = true;
      renderer.domElement.setAttribute('aria-label', mode === 'shell' ? 'Mô hình vỏ phòng 3D tương tác' : 'Mesh quét 3D có màu tương tác');
      renderer.domElement.setAttribute('role', 'img');
      renderer.domElement.tabIndex = 0;
      renderer.domElement.setAttribute('aria-description', 'Nhấn phím mũi tên để di chuyển góc nhìn. Kéo chuột để xoay, cuộn để thu phóng.');
      renderer.domElement.setAttribute('aria-keyshortcuts', 'ArrowUp ArrowDown ArrowLeft ArrowRight');
      const contextLost = (e) => { e.preventDefault(); if (!disposed) setError('Kết nối đồ họa bị gián đoạn. Hãy tải lại trang để mở mô hình.'); };
      renderer.domElement.addEventListener('webglcontextlost', contextLost);
      host.current.replaceChildren(renderer.domElement);
      const camera = new THREE.PerspectiveCamera(42, 1, 0.001, 10000);
      camera.up.set(0, 0, 1);
      controls = new OrbitControls(camera, renderer.domElement);
      controls.listenToKeyEvents(renderer.domElement);
      controls.enableDamping = true;
      controls.dampingFactor = 0.08;
      scene.add(new THREE.HemisphereLight(0xffffff, 0x71909a, 2.6));
      const light = new THREE.DirectionalLight(0xffffff, 2.2);
      light.position.set(5, -7, 12); scene.add(light);
      observer = new ResizeObserver(() => {
        if (disposed || !host.current) return;
        const width = Math.max(host.current.clientWidth, 1), height = Math.max(host.current.clientHeight, 1);
        renderer.setSize(width, height); camera.aspect = width / height; camera.updateProjectionMatrix();
      });
      observer.observe(host.current);
      function animate() { if (disposed) return; frame = requestAnimationFrame(animate); controls.update(); renderer.render(scene, camera); }
      animate();
      (async () => {
        try {
          const response = await fetch(url, { signal: controller.signal });
          if (!response.ok) throw new Error(`Không tải được mô hình (${response.status}).`);
          let object;
          if (mode === 'shell') {
            object = new OBJLoader().parse(await response.text());
            object.traverse((child) => {
              if (child.isMesh) {
                child.material?.dispose();
                child.material = new THREE.MeshStandardMaterial({ color: '#75c2b8', roughness: 0.9, side: THREE.DoubleSide, transparent: true, opacity: 0.83 });
                const lines = new THREE.LineSegments(new THREE.EdgesGeometry(child.geometry), new THREE.LineBasicMaterial({ color: '#296c69', transparent: true, opacity: 0.7 }));
                child.add(lines);
              }
            });
          } else {
            const buffer = await response.arrayBuffer();
            if (!buffer.byteLength) throw new Error('File .ply rỗng, không có dữ liệu để hiển thị.');
            let geometry;
            try {
              geometry = new PLYLoader().parse(buffer);
            } catch {
              throw new Error('File .ply không hợp lệ hoặc bị hỏng.');
            }
            const vertexCount = geometry?.attributes?.position?.count || 0;
            if (!vertexCount) throw new Error('File mesh chưa có điểm để hiển thị.');
            const hasFaces = Boolean(geometry.index && geometry.index.count >= 3);
            if (hasFaces) {
              if (!geometry.attributes.normal) geometry.computeVertexNormals();
              object = new THREE.Mesh(geometry, new THREE.MeshStandardMaterial({ color: geometry.hasAttribute('color') ? 0xffffff : '#79b7b5', vertexColors: geometry.hasAttribute('color'), side: THREE.DoubleSide, roughness: 1 }));
              const triangles = Math.floor(geometry.index.count / 3);
              if (!disposed) {
                setGeometryInfo(`${number.format(vertexCount)} đỉnh · ${number.format(triangles)} tam giác`);
                onInspect?.({ kind: 'mesh', vertexCount, triangles });
              }
            } else {
              object = new THREE.Points(geometry, new THREE.PointsMaterial({ color: geometry.hasAttribute('color') ? 0xffffff : '#5d9b98', vertexColors: geometry.hasAttribute('color'), size: 0.028, sizeAttenuation: true }));
              if (!disposed) {
                setGeometryInfo(`${number.format(vertexCount)} điểm · Đám mây điểm · tỷ lệ ước lượng từ ảnh`);
                onInspect?.({ kind: 'points', vertexCount, triangles: 0 });
              }
            }
          }
          if (disposed) { object.traverse(c => { c.geometry?.dispose(); c.material?.dispose?.(); }); return; }
          const bounds = new THREE.Box3().setFromObject(object);
          if (bounds.isEmpty() || ![...bounds.min.toArray(), ...bounds.max.toArray()].every(Number.isFinite)) throw new Error('Mô hình có tọa độ không hợp lệ.');
          scene.add(object);
          const overlay = new THREE.Group();
          scene.add(overlay);
          if (exportRef) exportRef.current = () => combinedPly(object,overlay);
          const bottom = Number.isFinite(floorElevation) ? floorElevation : bounds.min.z;
          const top = Number.isFinite(ceilingElevation) ? ceilingElevation : bounds.max.z;
          const clippingPlane = new THREE.Plane(new THREE.Vector3(0, 0, -1), top);
          clippingRef.current = (enabled,fraction) => {
            const model = repairRef.current.repair;
            const upper = model ? model.floor + model.height : top;
            clippingPlane.constant = fraction == null ? upper - Math.min(.18,(upper-bottom)/4) : bottom + (upper-bottom)*fraction;
            function clip(child) {
              if (!child.material) return;
              const materials = Array.isArray(child.material) ? child.material : [child.material];
              materials.forEach(material => {
                if (!!material.clippingPlanes?.length === enabled) return;
                material.clippingPlanes = enabled ? [clippingPlane] : [];
                material.needsUpdate = true;
              });
            }
            object.traverse(clip);
            overlay.traverse(clip);
          };
          overlayRef.current = () => {
            const {repair,showScan} = repairRef.current;
            object.visible = showScan || !repair;
            renderRepair(overlay,repair);
            clippingRef.current(...cutawayRef.current);
          };
          overlayRef.current();
          const center = bounds.getCenter(new THREE.Vector3()), size = bounds.getSize(new THREE.Vector3());
          const gridSize = Math.max(Math.ceil(Math.max(size.x, size.y) * 1.5), 4);
          const grid = new THREE.GridHelper(gridSize, gridSize, '#becdd1', '#d9e2e5');
          grid.rotation.x = Math.PI / 2;
          grid.position.set(center.x, center.y, Number.isFinite(floorElevation) ? floorElevation - 0.04 : bounds.min.z - 0.04);
          scene.add(grid);
          const reset = () => {
            const fit = new THREE.Box3().setFromObject(overlay);
            if (object.visible || fit.isEmpty()) fit.union(bounds);
            const radius = Math.max(fit.getSize(new THREE.Vector3()).length() / 2, 0.25);
            fit.getCenter(center);
            const verticalFov = THREE.MathUtils.degToRad(camera.fov);
            const fitFov = Math.min(verticalFov, 2 * Math.atan(Math.tan(verticalFov / 2) * camera.aspect));
            const studio = cutawayRef.current[1] != null;
            const distance = radius / Math.sin(fitFov / 2) * (studio ? 1.03 : 1.08);
            const direction = new THREE.Vector3(1.2, -1.55, studio?2.25:1.15);
            if (entrance) {
              // Look down from the open side so nearby walls don't hide the
              // fixtures in a small room. The footprint is counterclockwise.
              const {start_xy:a,end_xy:b,span_m:width}=entrance;
              direction.set(b[1]-a[1],a[0]-b[0],width*4.5);
            }
            camera.position.copy(center).add(direction.normalize().multiplyScalar(distance));
            camera.near = radius / 1000; camera.far = radius * 1000; camera.updateProjectionMatrix();
            controls.target.copy(center); controls.minDistance = radius * 0.1; controls.maxDistance = radius * 20; controls.update();
          };
          resetRef.current = reset; reset(); setLoading(false);
        } catch (e) { if (!disposed && e.name !== 'AbortError') { setError(e.message || 'Không thể mở mô hình 3D.'); setLoading(false); } }
      })();
      return () => {
        overlayRef.current = null;
        if (exportRef) exportRef.current = null;
        disposed = true; controller.abort(); cancelAnimationFrame(frame); observer?.disconnect(); controls?.dispose(); resetRef.current = null; clippingRef.current = null;
        renderer.domElement.removeEventListener('webglcontextlost', contextLost);
        scene.traverse((item) => { item.geometry?.dispose(); const materials = Array.isArray(item.material) ? item.material : [item.material]; materials.forEach(m => m?.dispose()); });
        renderer.dispose(); renderer.forceContextLoss(); renderer.domElement.remove();
      };
    } catch (e) {
      setLoading(false); setError('Trình duyệt chưa khởi tạo được đồ họa 3D. Hãy bật WebGL hoặc thử trình duyệt khác.');
      renderer?.dispose(); controls?.dispose(); observer?.disconnect();
      return () => { disposed = true; controller.abort(); cancelAnimationFrame(frame); };
    }
  }, [url, mode, floorElevation, ceilingElevation, entrance]);
  return <div className="viewer-area">
    <div className="viewer-canvas" ref={host} />
    {!url && <div className="viewer-empty"><div className="empty-icon"><Icon name="scan" size={38}/></div><h3>Không gian chờ được khám phá</h3><p>Chọn một lượt quét và dựng mô hình.<br/>Kết quả 3D sẽ xuất hiện tại đây.</p></div>}
    {url && loading && <div className="viewer-message"><span className="spinner"/><span>Đang mở mô hình 3D…</span></div>}
    {url && error && <div className="viewer-message viewer-error" role="alert"><Icon name="alert"/><span>{error}</span></div>}
    {url && !error && !loading && <><div className="viewer-meta">{repair ? 'Màu xanh dương · Phần bổ sung' : geometryInfo || 'Vỏ phòng từ cấu trúc quan sát'}</div><div className="viewer-hint">Kéo để xoay <span>·</span> Cuộn để thu phóng <span>·</span> Phím mũi tên để di chuyển</div><div className="grid-note">Lưới 1 m <span>·</span> Z hướng lên</div></>}
  </div>;
}

function Footprint({ structure }) {
  const fp = structure?.footprint;
  const segments = fp?.segments || [];
  const manual=segments.some(s=>s.kind==='manual_wall' || s.kind==='manual_open');
  if (!segments.length) return <div className="footprint-empty">Chưa có đủ bằng chứng để thể hiện biên phòng.</div>;
  const points = segments.flatMap(seg => [seg.start_xy, seg.end_xy]).filter(p => p?.length === 2 && p.every(Number.isFinite));
  if (!points.length) return <div className="footprint-empty">Chưa có biên phòng hợp lệ.</div>;
  const xs = points.map(p => p[0]), ys = points.map(p => -p[1]);
  const minX = Math.min(...xs), maxX = Math.max(...xs), minY = Math.min(...ys), maxY = Math.max(...ys);
  const width = Math.max(maxX - minX, 0.5), height = Math.max(maxY - minY, 0.5), pad = Math.max(width, height) * 0.12;
  return <div className="footprint-body"><svg className="footprint-svg" viewBox={`${minX-pad} ${minY-pad} ${width+pad*2} ${height+pad*2}`} role="img" aria-label={manual?'Biên đã sửa và các cạnh để hở':'Mặt bằng X/Y phân biệt đoạn quan sát, đoạn suy ra và khoảng chưa biết'}>
    {fp.is_closed && fp.vertices_xy?.length > 2 && <polygon points={fp.vertices_xy.map(p => `${p[0]},${-p[1]}`).join(' ')} fill="#e1f2ed" />}
    {segments.map((seg,i) => <line key={i} x1={seg.start_xy[0]} y1={-seg.start_xy[1]} x2={seg.end_xy[0]} y2={-seg.end_xy[1]} className={`line-${seg.kind}`} vectorEffect="non-scaling-stroke"><title>{seg.kind==='manual_wall'?'Đã sửa':seg.kind==='manual_open'?'Để hở':seg.kind === 'observed_wall' ? 'Đã quan sát' : seg.kind === 'unknown_gap' ? 'Chưa biết' : 'Suy từ giao góc'} · {number.format(seg.length_m)} m</title></line>)}
  </svg><div className="legend">{manual ? <><span><i className="manual"/>Đã sửa</span><span><i className="manual open"/>Để hở</span></> : <><span><i className="observed"/>Quan sát</span><span><i className="inferred"/>Suy giao góc</span><span><i className="unknown"/>Chưa biết</span></>}</div></div>;
}

function App() {
  const [sources, setSources] = useState([]), [sourceId, setSourceId] = useState(''), [regionId, setRegionId] = useState('full');
  const [jobs, setJobs] = useState([]), [selectedId, setSelectedId] = useState(initialJob), [job, setJob] = useState(null);
  const [structure, setStructure] = useState(null), [mode, setMode] = useState('mesh'), [cutaway, setCutaway] = useState(true), [fitSignal, setFitSignal] = useState(0);
  const [sourceError, setSourceError] = useState(''), [jobError, setJobError] = useState(''), [structureError, setStructureError] = useState('');
  const [submitting, setSubmitting] = useState(false), [loadingJob, setLoadingJob] = useState(false);
  const guided=integrated && query.has('job') && !query.has('advanced');
  const [editing,setEditing]=useState(false);
  const [connecting,setConnecting]=useState(false);
  const [handoffError,setHandoffError]=useState('');
  const handoff=useRef(null);
  useEffect(()=>()=>{
    handoff.current?.abort();
    setConnecting(false);
    setHandoffError('');
  },[selectedId]);
  const [localFile, setLocalFile] = useState(null), [localInspect, setLocalInspect] = useState(null);
  const localInputRef = useRef(null);
  const source = sources.find(s => s.id === sourceId);
  const resultSource = sources.find(s => s.id === job?.source_id);
  const resultRegion = resultSource?.regions?.find(r => r.id === job?.region_id);
  const resultRegionLabel = resultRegion?.name || (job?.region_id === 'full' ? 'Toàn bộ lượt quét' : job?.region_id);
  const processing = job?.status === 'RUNNING' || job?.status === 'QUEUED';
  const artifacts = job?.status === 'SUCCEEDED' ? job.result?.artifacts || {} : {};
  const selection = useRooms(structure,artifacts.mesh_ply?.url);
  const room = selection.room;
  const activeStructure = room?.structure || structure;
  const repaired = localFile ? null : selection.repaired;
  const geometry = repaired ? ['Biên đã sửa · Ước tính','complete'] :
    selection.entrance || room?.structure.boundary_correction ? ['Đã tách phòng · Biên ước tính','partial'] :
    room ? ['Đã tách phòng · Biên khép kín','complete'] :
    GEOMETRY[job?.result?.geometry_status] || ['Chưa có kết quả cấu trúc', 'insufficient'];

  useEffect(() => {
    const abort = new AbortController();
    getJson('/api/v1/sources', { signal: abort.signal }).then(data => { setSources(data.sources || []); setSourceId(data.sources?.[0]?.id || ''); }).catch(e => { if (e.name !== 'AbortError') setSourceError(`Không đọc được lượt quét. ${e.message}`); });
    return () => abort.abort();
  }, []);
  useEffect(() => {
    if (guided) return;
    let cancelled = false, timer; const abort = new AbortController();
    async function refresh() {
      try { const data = await getJson('/api/v1/jobs', { signal: abort.signal }); if (!cancelled) setJobs(data.jobs || []); }
      catch (e) { if (!cancelled && e.name !== 'AbortError') setJobError(`Không đọc được lịch sử xử lý. ${e.message}`); }
      if (!cancelled) timer = setTimeout(refresh, 4000);
    }
    refresh(); return () => { cancelled = true; abort.abort(); clearTimeout(timer); };
  }, []);
  useEffect(() => {
    const url = new URL(location.href);
    if (selectedId) { url.searchParams.set('job', selectedId); localStorage.setItem('roomscan-job', selectedId); }
    else { url.searchParams.delete('job'); if(!integrated)localStorage.removeItem('roomscan-job'); }
    history.replaceState({}, '', url);
    setStructure(null); setStructureError(''); setMode('mesh'); setJobError(''); setJob(null);
    if (!selectedId) return;
    let cancelled = false, timer; const abort = new AbortController(); setLoadingJob(true);
    async function poll() {
      try {
        const data = await getJson(`/api/v1/jobs/${encodeURIComponent(selectedId)}`, { signal: abort.signal });
        if (cancelled) return;
        setJob(data); setLoadingJob(false); setJobError('');
        if (data.status === 'RUNNING' || data.status === 'QUEUED') timer = setTimeout(poll, 1100);
      } catch (e) { if (!cancelled && e.name !== 'AbortError') { setLoadingJob(false); setJobError(e.message); } }
    }
    poll(); return () => { cancelled = true; abort.abort(); clearTimeout(timer); };
  }, [selectedId]);
  const structureUrl = artifacts.room_structure?.url;
  useEffect(() => {
    if (!structureUrl) { setStructure(null); return; }
    const abort = new AbortController();
    getJson(structureUrl, { signal: abort.signal }).then(setStructure).catch(e => { if (e.name !== 'AbortError') setStructureError(`Không đọc được cấu trúc phòng. ${e.message}`); });
    return () => abort.abort();
  }, [structureUrl]);

  useEffect(() => {
    const objectUrl = localFile?.url;
    return () => { if (objectUrl) URL.revokeObjectURL(objectUrl); };
  }, [localFile]);

  function handleOpenLocalPly(event) {
    const file = event.target.files?.[0];
    event.target.value = '';
    if (!file) return;
    const objectUrl = URL.createObjectURL(file);
    setSelectedId('');
    setJob(null);
    setStructure(null);
    setJobError('');
    setStructureError('');
    setLoadingJob(false);
    setMode('mesh');
    setCutaway(true);
    setLocalInspect(null);
    setLocalFile({ name: file.name, size: file.size, url: objectUrl });
  }

  async function startJob(e) {
    e.preventDefault(); if (!sourceId || submitting) return;
    setSubmitting(true); setLocalFile(null); setLocalInspect(null); setJobError(''); setSelectedId(''); setJob(null); setStructure(null); setMode('mesh');
    try {
      const created = await getJson('/api/v1/jobs', lidarRequest(sourceId,regionId));
      setJobs(old => [created, ...old.filter(j => j.id !== created.id)]); setSelectedId(created.id);
    } catch(e) { setJobError(e.message); }
    finally { setSubmitting(false); }
  }
  const viewerDimensions = localFile ? {} : (room?.structure.dimensions || job?.result?.dimensions || {});
  const dimensions = localFile ? {} : (repaired?.dimensions || activeStructure?.dimensions || viewerDimensions);
  const activeStage = STAGES.findIndex(s => s[0] === job?.stage);
  const shellUrl = repaired?.obj || (room ? selection.files.shell : artifacts.room_shell_obj?.url);
  const pendingStructure = structureUrl && !structure && !structureError;
  const modelUrl = localFile ? localFile.url : (mode === 'shell' ? shellUrl : selection.mesh);
  const shellAvailable = !localFile && Boolean(shellUrl);

  async function continueRoom(step,justSaved=false) {
    if (connecting || (editing && !justSaved) || !job || !structure) return;
    const controller=new AbortController();
    handoff.current=controller;
    const signal=controller.signal;
    setConnecting(true);setHandoffError('');
    try {
      const api='/api/studio/runs';
      const {runs}=await getJson(api,{signal});
      // Reuse detections only when they belong to this exact reconstruction.
      let target=runs.find(r=>r.job_id===job.id && (r.stage==='done' ? r.detection : r.stage!=='failed'));
      if (!target) {
        const body=new FormData();
        body.set('mode','job');body.set('source',job.id);
        target=await getJson(api,{method:'POST',body,signal});
      }
      const params=new URLSearchParams({run:target.id,room:room?.index||0,clean:selection.clean?1:0,step});
      if (!signal.aborted) location.assign('/?'+params);
    } catch(e) {
      if(!signal.aborted){setConnecting(false);setHandoffError(e.message);}
    }
  }

  if (guided) {
    const files=Object.fromEntries(Object.entries(artifacts).map(([key,item])=>[key,item.url]));
    const run=job && {id:job.id,depth:'lidar',title:resultSource?.name||job.source_id,
      frame_count:resultSource?.frames,geometry:job.result?.geometry_status,dimensions:job.result?.dimensions,
      reflection_filter:job.result?.reflection_filter,
      labels:ARTIFACT_NAMES,files:{...files,mesh:files.mesh_ply,mesh_before_reflection:files.mesh_before_reflection_ply,reflection_report:files.reflection_report,shell:files.room_shell_obj,structure:structureUrl,outline:files.preview_structure}};
    return <Flow step={2} Icon={Icon}>
      {handoffError && <p role="alert" className="ar-warn">{handoffError}</p>}
      {connecting && <p role="status">Đang chuẩn bị nhận diện cửa và đồ đạc…</p>}
      {job?.status==='SUCCEEDED' ?
        <RoomResult {...{Viewer,Icon,getJson,editing,setEditing,selection,connecting,run}}
          tab={mode} show={(next,saved)=>['edit','boxes'].includes(next)?continueRoom(next,saved):setMode(next)}
          scan={structure} scanError={structureError} footprint={<Footprint structure={repaired||activeStructure}/>}/> :
        <div className="ar-panel ar-center" role="status">
          {jobError||job?.status==='FAILED'?
            <><h2>Chưa dựng được phòng</h2><p role="alert">{jobError||job.error?.message||'Hãy chọn lại lượt quét.'}</p></> :
            <><span className="spinner"/><h2>{STAGES[activeStage]?.[1]||'Đang chuẩn bị lượt quét…'}</h2>
              <p>{run?.title}</p><progress max={STAGES.length} value={activeStage+1}/>
              <p>Bạn có thể mở lại phòng từ trang đầu trong lúc chờ.</p></>}
        </div>}
    </Flow>;
  }

  return <><header className="topbar"><a className="brand" href="/" aria-label="RoomScan trang chính"><span className="brand-mark"><Icon name="cube" size={27}/></span><span>Room<span className="brand-light">Scan</span></span></a><div className="topbar-subtitle">Không gian thực. Góc nhìn mới.</div><div className="local-label"><span/>Phiên làm việc trên máy</div></header>
    <main className="workspace">
      {integrated && <nav className="ar-links"><a href="/">← Chọn dữ liệu</a>
        {!localFile && job?.status === 'SUCCEEDED' && <>
          <button disabled={connecting||editing||!structure} onClick={()=>continueRoom('boxes')}>Nhận diện cửa và đồ đạc →</button>
          <button disabled={connecting||editing||!structure} onClick={()=>continueRoom('edit')}>Thiết kế nội thất →</button>
          {editing && <span>Lưu hoặc hủy bản sửa trước khi tiếp tục.</span>}
          {connecting && <span role="status">Đang chuyển phòng…</span>}
          {handoffError && <span role="alert">{handoffError}</span>}
        </>}
        <a href="/?view=design">Mở thiết kế đã lưu ↗</a></nav>}
      <div className="page-heading"><div><p className="eyebrow">KHÔNG GIAN LÀM VIỆC</p><h1>Dựng lại không gian.</h1><p className="heading-copy">Từ dữ liệu quét đến mô hình 3D có thể khám phá.</p></div><span className="pill">RGB-D <span>+</span> Pose</span></div>
      <div className="workspace-grid"><aside className="sidebar"><section className="card input-card"><div className="card-heading"><span className="section-icon"><Icon name="scan"/></span><h2>Dữ liệu quét</h2></div><p className="card-copy">Chọn dữ liệu và vùng không gian cho một lượt dựng mới.</p>
        <form onSubmit={startJob}><label htmlFor="source">Lượt quét</label><div className="select-wrap"><select id="source" value={sourceId} onChange={e => { setSourceId(e.target.value); setRegionId('full'); }} disabled={!sources.length || submitting}><option value="" disabled>{sources.length ? 'Chọn lượt quét' : 'Đang đọc dữ liệu…'}</option>{sources.map(s => <option value={s.id} key={s.id}>{s.name || s.id}</option>)}</select><Icon name="chevron" size={17}/></div>
        <label htmlFor="region">Vùng xử lý</label><div className="select-wrap"><select id="region" value={regionId} onChange={e => setRegionId(e.target.value)} disabled={!source || submitting}>{(source?.regions || [{ id: 'full', name: 'Toàn bộ lượt quét' }]).map(r => <option key={r.id} value={r.id}>{r.name || r.id}</option>)}</select><Icon name="chevron" size={17}/></div>
        {source && <div className="source-facts"><span>{Number.isFinite(source.frames) ? `${number.format(source.frames)} khung hình` : 'Gói quét có cảm biến'}</span><span>RGB · Độ sâu · Vị trí</span></div>}
        {sourceError && <p className="error-text" role="alert">{sourceError}</p>}
        {!sourceError && !sources.length && <p className="muted small">Nguồn quét cần có trong thư mục dữ liệu của máy chủ.</p>}
        <button className="primary-button" type="submit" disabled={!source || submitting}>{submitting ? <span className="spinner light"/> : <Icon name="play" size={18}/>} {submitting ? 'Đang tạo lượt xử lý…' : 'Dựng mô hình'}</button></form>
        <div className="local-ply-box">
          <input ref={localInputRef} type="file" accept=".ply" className="sr-only" aria-label="Chọn file .ply từ máy" onChange={handleOpenLocalPly}/>
          <button className="secondary-button" type="button" onClick={() => localInputRef.current?.click()}><Icon name="folder" size={18}/>Mở mesh từ máy</button>
        </div>
        <p className="input-note">Chọn Toàn bộ lượt quét để tự tìm từng phòng. Với file PLY riêng, dùng mục PLY ở trang Quét phòng để phân tích cấu trúc.</p>
      </section>
      <section className="card job-card"><div className="card-heading"><span className="section-icon"><Icon name="clock"/></span><h2>Lượt xử lý</h2></div>
        <label className="sr-only" htmlFor="jobs">Xem lại lượt xử lý</label><div className="select-wrap history-select"><select id="jobs" value={selectedId} onChange={e => { setLocalFile(null); setLocalInspect(null); setSelectedId(e.target.value); }}><option value="">Chọn lượt đã xử lý</option>{selectedId && !jobs.some(j => j.id === selectedId) && <option value={selectedId}>{selectedId.slice(0,8)}</option>}{jobs.map(j => <option value={j.id} key={j.id}>{j.source_id} · {formatTime(j.created_at)} · {STATE_LABEL[j.status] || j.status}</option>)}</select><Icon name="chevron" size={17}/></div>
        <div className="job-state" aria-live="polite">{loadingJob ? <><span className="spinner"/>Đang đọc lượt xử lý…</> : job ? <><span className={`state-symbol ${job.status.toLowerCase()}`}>{job.status === 'SUCCEEDED' ? <Icon name="check" size={17}/> : job.status === 'FAILED' ? <Icon name="alert" size={17}/> : <Icon name="clock" size={17}/>}</span>{STATE_LABEL[job.status] || job.status}</> : <span className="muted">Chưa chọn lượt xử lý</span>}</div>
        {job && <><ol className="stage-list">{STAGES.map(([key,label],i) => { const done = job.status === 'SUCCEEDED' || (activeStage > i && job.status !== 'QUEUED'); const current = processing && job.stage === key; return <li key={key} className={done ? 'done' : current ? 'current' : ''}><span className="stage-marker">{done ? <Icon name="check" size={12}/> : ''}</span><span>{label}</span>{current && <span className="spinner"/>}</li>; })}</ol><p className="job-id">Mã lượt: <span>{job.id}</span></p></>}
        {job?.status === 'FAILED' && <div className="notice error" role="alert"><Icon name="alert"/><div><strong>Chưa tạo được kết quả</strong><p>{job.error?.message || 'Quá trình xử lý bị gián đoạn. Bạn có thể tạo một lượt mới.'}</p>{job.error?.code && <code>{job.error.code}</code>}</div></div>}
        {jobError && <p className="error-text" role="alert">{jobError}</p>}
      </section><div className="sidebar-note"><Icon name="cube" size={18}/><p>Khám phá hình học sơ bộ từ dữ liệu quét. Kết quả chưa thay thế phép đo thi công.</p></div></aside>
      <div className="results-column"><section className="card viewer-card"><div className="viewer-header"><div><p className="eyebrow">GÓC NHÌN TƯƠNG TÁC</p><h2>Không gian 3D</h2>{localFile ? <div className="result-context"><span>File trên máy: <strong>{localFile.name}</strong></span><span>Tỷ lệ: <strong>Ước lượng từ ảnh</strong></span></div> : job && <div className="result-context"><span>Lượt đang xem: <strong>{resultSource?.name || job.source_id}</strong></span><span>Vùng cấu trúc: <strong>{room ? 'Phòng '+room.index+' · Tự động' : resultRegionLabel}</strong></span></div>}</div><div className="viewer-actions"><div className="view-tabs" role="group" aria-label="Chế độ mô hình"><button type="button" className={mode==='mesh'?'active':''} onClick={() => setMode('mesh')}>Lượt quét 3D</button><button type="button" className={mode==='shell'?'active':''} disabled={editing || !shellAvailable} onClick={() => setMode('shell')} title={!shellAvailable ? 'Vỏ phòng chỉ có khi đủ bằng chứng khép kín.' : 'Xem vỏ phòng suy ra'}>Vỏ phòng</button></div><button className="icon-button" type="button" onClick={() => setFitSignal(v => v+1)} disabled={!modelUrl} title="Vừa khung mô hình" aria-label="Vừa khung mô hình"><Icon name="reset" size={18}/></button></div></div>
      <div className="view-options"><label><input type="checkbox" checked={cutaway} disabled={!modelUrl} onChange={e => setCutaway(e.target.checked)}/>Mở mặt trên để nhìn vào trong</label><span>Chỉ thay đổi cách xem, file tải giữ nguyên</span></div>
      {!editing && <RoomPicker selection={selection} onSelect={()=>setMode('mesh')}/>}
      {pendingStructure || (selection.rooms.length>0 && !modelUrl && !selection.error) ?
        <div className="ar-center" role="status"><span className="spinner"/>Đang tách phòng…</div> :
      <RoomRepair key={modelUrl} Viewer={Viewer} onEditing={setEditing} structure={mode==='mesh' && !localFile?activeStructure:null}
        repairState={selection.repairState} connecting={connecting}
        onContinue={integrated && !localFile ? ()=>continueRoom('edit',true) : null}
        url={modelUrl} mode={mode} floorElevation={dimensions.floor_elevation_z_m}
        ceilingElevation={dimensions.ceiling_elevation_z_m} cutaway={cutaway} cutFraction={room?0.72:undefined}
        entrance={selection.entrance} fitSignal={fitSignal} onInspect={setLocalInspect}/>}
      <div className="viewer-footer"><span className={`geometry-badge ${localFile ? 'partial' : (job?.status === 'SUCCEEDED' ? geometry[1] : 'empty')}`}>{localFile ? (localInspect?.kind === 'points' ? 'Đám mây điểm · tỷ lệ ước lượng từ ảnh' : 'Mesh mở từ máy · chưa tách kích thước khung') : (job?.status === 'SUCCEEDED' ? <><Icon name={geometry[1] === 'complete' ? 'check' : 'alert'} size={16}/> {geometry[0]}</> : processing ? 'Mô hình sẽ xuất hiện khi xử lý hoàn tất' : 'Chưa có mô hình')}</span><span>{localFile ? (localInspect?.kind === 'points' ? 'Đám mây điểm · tỷ lệ ước lượng từ ảnh' : 'Mô hình .ply cục bộ trên máy') : (mode==='shell' ? (repaired ? 'Vỏ theo biên đã lưu' : room && !dimensions.room_height_m ? 'Vỏ hở trần · Cao theo đỉnh tường' : 'Vỏ phòng suy ra') : selection.cleanup ? 'Mesh đã hậu kỳ' : 'Bề mặt dựng từ dữ liệu quét')}</span></div></section>
      <section className="metrics" aria-label="Thông số hình học">{[['Diện tích sàn','footprint_area_m2','m²'],['Chiều cao phòng','room_height_m','m'],['Thể tích','room_volume_m3','m³']].map(([label,key,unit]) => <div className="metric-card" key={key}><div className="metric-label">{label}</div><div className={Number.isFinite(dimensions[key]) ? 'metric-value' : 'metric-value unknown-value'}>{Number.isFinite(dimensions[key]) ? <>{number.format(dimensions[key])}<span>{unit}</span></> : 'Chưa đủ dữ liệu'}</div></div>)}</section>
      <div className="bottom-grid"><section className="card footprint-card"><div className="card-heading"><h2>{repaired?'Biên phòng đã sửa':'Biên phòng quan sát'}</h2><span className="secondary-label">Mặt bằng X/Y · mét</span></div>{structureError ? <p className="error-text" role="alert">{structureError}</p> : <Footprint structure={repaired || activeStructure}/>}</section>
      {room ? <section className="card download-card">
        <div className="card-heading"><h2>Tải phòng {room.index}</h2><Icon name="down" size={19}/></div>
        <RoomFiles selection={selection}/>
        <p className="download-note">Chọn Toàn cảnh để tải dữ liệu gốc của lượt quét.</p>
      </section> : <section className="card download-card"><div className="card-heading"><h2>Mang kết quả đi</h2><Icon name="down" size={19}/></div><p className="card-copy">{repaired?'Vỏ OBJ dùng biên đã lưu. Mesh và JSON bên dưới là kết quả quét gốc.':'Tải mô hình và dữ liệu của lượt xử lý này.'}</p><div className="download-list">{['mesh_ply','room_shell_obj','room_structure','result_manifest'].map(key => artifacts[key] ? <a className="download-row" href={artifacts[key].url} download key={key}><span><Icon name={key==='mesh_ply'||key==='room_shell_obj'?'cube':'down'} size={18}/>{ARTIFACT_NAMES[key]}</span><Icon name="down" size={17}/></a> : <div className="download-row disabled" key={key} aria-disabled="true"><span><Icon name={key==='mesh_ply'||key==='room_shell_obj'?'cube':'down'} size={18}/>{ARTIFACT_NAMES[key]}</span><span>—</span></div>)}</div>{job?.status === 'SUCCEEDED' && !shellAvailable && <p className="download-note">Chưa có vỏ phòng: dữ liệu chưa xác định được biên kín có hỗ trợ.</p>}{Object.keys(artifacts).some(k => !['mesh_ply','room_shell_obj','room_structure','result_manifest'].includes(k)) && <details className="artifact-details"><summary>Ảnh và hồ sơ xử lý</summary>{Object.entries(artifacts).filter(([key]) => !['mesh_ply','room_shell_obj','room_structure','result_manifest'].includes(key)).map(([key,item]) => <a href={item.url} download key={key}>{ARTIFACT_NAMES[key] || item.filename}<Icon name="down" size={15}/></a>)}</details>}</section>}</div>
      </div></div><footer className="page-footer"><span>RoomScan · Bản demo tái dựng không gian</span><span>Dữ liệu ở trên máy của bạn</span></footer>
    </main></>;
}

const integrated = document.documentElement.dataset.studio === 'true';
const query = new URLSearchParams(location.search);
createRoot(document.getElementById('root')).render(
  integrated && !query.has('advanced') && !query.has('job')
    ? <Studio Viewer={Viewer} Icon={Icon} getJson={getJson} formatTime={formatTime}/>
    : <App/>
);
