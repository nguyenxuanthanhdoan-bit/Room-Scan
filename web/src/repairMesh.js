import * as THREE from 'three';
import { PLYExporter } from 'three/addons/exporters/PLYExporter.js';

export function renderRepair(layer, model) {
  for (const child of layer.children) {
    child.geometry.dispose();
    child.material.dispose();
  }
  layer.clear();
  if (!model) return;
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute('position',new THREE.Float32BufferAttribute(model.vertices.flat(),3));
  geometry.setIndex(model.surfaces.flatMap(surface=>surface.indices));
  const color = new THREE.Color('#468fc8');
  const colors = model.vertices.flatMap(() => color.toArray());
  geometry.setAttribute('color',new THREE.Float32BufferAttribute(colors,3));
  const material = new THREE.MeshStandardMaterial({
    side:THREE.DoubleSide, transparent:true, opacity:0.59, vertexColors:true, flatShading:true,
    roughness:1, polygonOffset:true, polygonOffsetFactor:1, polygonOffsetUnits:1,
  });
  layer.add(new THREE.Mesh(geometry,material));
  const edges = new THREE.EdgesGeometry(geometry);
  layer.add(new THREE.LineSegments(edges,new THREE.LineBasicMaterial({color:'#296893',transparent:true,opacity:0.78})));
}

export function combinedPly(mesh, layer) {
  if (!mesh.isMesh || !layer.children.length) throw new Error('Cần mesh tam giác và phần bổ sung để ghép PLY.');
  return exportPly(mesh,layer);
}

export function exportPly(mesh, layer) {
  const group = new THREE.Group();
  const scan = mesh.clone();
  const colors = mesh.geometry.getAttribute('color');
  if (colors) {
    // PLYExporter truncates sRGB bytes. Shift by half a byte to round-trip the
    // original 8-bit colours after the loader's linear float conversion.
    const copy = colors.clone();
    const color = new THREE.Color();
    for (let i=0; i<copy.count; i++) {
      color.fromBufferAttribute(colors,i).convertLinearToSRGB().addScalar(0.5/255).convertSRGBToLinear();
      copy.setXYZ(i,color.r,color.g,color.b);
    }
    scan.geometry = new THREE.BufferGeometry();
    scan.geometry.setAttribute('position',mesh.geometry.getAttribute('position'));
    scan.geometry.setIndex(mesh.geometry.index);
    scan.geometry.setAttribute('color',copy);
  }
  group.add(scan);
  if (layer) group.add(layer.clone());
  const data = new PLYExporter().parse(group, null, {
    binary:true, littleEndian:true, excludeAttributes:['normal','uv'],
  });
  if (!data) throw new Error('Không xuất được mesh đã ghép.');
  return data;
}
