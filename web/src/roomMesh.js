import { BufferGeometry, Float32BufferAttribute, Mesh } from 'three';
import { PLYLoader } from 'three/addons/loaders/PLYLoader.js';
import { exportPly } from './repairMesh.js';
import { inRoom } from './roomSegmentation.js';
import { removeFragments, finishSurfaces } from './roomCleanup.js';

export function extractRoomPly(buffer, room, cleanup=null, projection=null) {
  const original = buffer.isBufferGeometry ? buffer : new PLYLoader().parse(buffer);
  const {position,color} = original.attributes;
  const ring = room.footprint.vertices_xy;
  const {floor_elevation_z_m:floor,ceiling_elevation_z_m:ceiling} = room.dimensions;
  if (!original.index || !position) throw new Error('Mesh cần có mặt tam giác để tách phòng.');
  const indices = new Int32Array(position.count).fill(-1);
  const vertices = [], colors = [], faces = [], clipped = [];
  const entrance = room.inferred_entry_width_m ? room.footprint.unknown_gaps[0] : null;
  // Keep the original triangles and colours. Drop unreferenced vertices so the
  // camera and exported bounds cover just the selected room.
  for (let i=0;i<position.count;i++) {
    const z=position.getZ(i);
    if (z<floor-0.10 || (ceiling!=null && z>ceiling+0.10)) continue;
    const x=position.getX(i), y=position.getY(i);
    if (entrance) {
      // The ring is CCW. Trim tightly along the threshold but retain the full
      // depth of fittings and uneven wall surfaces along the other sides.
      const {start_xy:a,end_xy:b,span_m:length}=entrance;
      const dx=b[0]-a[0], dy=b[1]-a[1];
      const side=((y-a[1])*dx-(x-a[0])*dy)/length;
      const along=((x-a[0])*dx+(y-a[1])*dy)/length;
      if (along>=-0.16 && along<=length+0.16 && side< -0.035) continue;
    }
    if (inRoom(x,y,ring,entrance?0.16:room.boundary_correction?0.14:0.10)) indices[i]=-2;
  }
  const triangles = original.index.array;
  for (let i=0;i<triangles.length;i+=3) {
    if (indices[triangles[i]]===-1 || indices[triangles[i+1]]===-1 || indices[triangles[i+2]]===-1) continue;
    clipped.push(triangles[i],triangles[i+1],triangles[i+2]);
  }
  if (!clipped.length) throw new Error('Không tìm thấy tam giác trong biên phòng này.');
  const kept=cleanup ? removeFragments(position,clipped) : clipped;
  for (const v of kept) {
    if (indices[v]===-2) {
      indices[v]=vertices.length/3;
      vertices.push(position.getX(v),position.getY(v),position.getZ(v));
      if (color) colors.push(color.getX(v),color.getY(v),color.getZ(v));
    }
    faces.push(indices[v]);
  }
  // Retain source indices before adding inferred surfaces. Recognition
  // can only vote for points that were observed in the selected mesh.
  if (projection) projection.retained = Uint8Array.from(indices, index=>index>=0 ? 1 : 0);
  if (cleanup) {
    cleanup.removed_triangles=(clipped.length-kept.length)/3;
    Object.assign(cleanup,finishSurfaces(vertices,colors,faces,room));
  }
  const geometry = new BufferGeometry();
  geometry.setAttribute('position',new Float32BufferAttribute(vertices,3));
  if (colors.length) geometry.setAttribute('color',new Float32BufferAttribute(colors,3));
  geometry.setIndex(faces);
  return exportPly(new Mesh(geometry));
}
