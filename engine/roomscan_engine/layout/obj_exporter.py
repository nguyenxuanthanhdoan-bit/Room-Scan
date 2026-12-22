"""
Exports supported structural room shell (floor, walls, and ceiling when observed) to Wavefront .obj
in right-handed Z-up meters. Explicitly labels surface shell provenance without claiming watertight CAD solid.
"""

import math
from typing import Any, Dict, List, Tuple
import numpy as np

from roomscan_engine.layout.geometry_utils import triangulate_polygon_2d_ear_clipping


def export_room_shell_obj(
    structure: Dict[str, Any],
    output_obj_path: str,
) -> Dict[str, Any]:
    """
    Exports room_shell.obj from validated RoomStructureV1 geometry.
    Requires floor observed and valid closed footprint polygon (or fails cleanly).
    Uses ceiling elevation if observed; otherwise uses observed wall top elevations (no fake ceiling).
    """
    footprint = structure["footprint"]
    floor_info = structure["floor"]
    ceiling_info = structure["ceiling"]
    walls = structure["walls"]

    if floor_info["status"] != "observed" or not footprint.get("is_closed") or not footprint.get("is_valid_polygon"):
        raise ValueError("Cannot export closed room_shell.obj: floor or closed valid footprint is missing.")

    verts_xy = footprint["vertices_xy"]
    if len(verts_xy) < 3:
        raise ValueError("Footprint has fewer than 3 vertices.")

    floor_z = float(floor_info["elevation_z_m"])
    ceil_observed = (ceiling_info["status"] == "observed" and ceiling_info["elevation_z_m"] is not None)
    ceil_z = float(ceiling_info["elevation_z_m"]) if ceil_observed else None

    # Validate finite coordinates
    for x, y in verts_xy:
        if not (math.isfinite(x) and math.isfinite(y)):
            raise ValueError(f"Non-finite footprint coordinate: ({x}, {y})")
    if not math.isfinite(floor_z) or (ceil_z is not None and not math.isfinite(ceil_z)):
        raise ValueError("Non-finite floor/ceiling elevation.")

    vertices: List[Tuple[float, float, float]] = []
    faces_by_group: Dict[str, List[Tuple[int, int, int]]] = {
        "floor": [],
        "walls": [],
    }
    if ceil_observed:
        faces_by_group["ceiling"] = []

    def add_vertex(x: float, y: float, z: float) -> int:
        vertices.append((float(x), float(y), float(z)))
        return len(vertices)  # 1-based OBJ index

    # 1. Floor polygon (ear-clipping)
    floor_tris = triangulate_polygon_2d_ear_clipping(verts_xy)
    floor_v_ids = [add_vertex(x, y, floor_z) for x, y in verts_xy]
    for i0, i1, i2 in floor_tris:
        faces_by_group["floor"].append((floor_v_ids[i0], floor_v_ids[i1], floor_v_ids[i2]))

    # 2. Walls (one quad = 2 triangles per ordered edge, bounded by observed top or ceiling Z)
    n_w = len(verts_xy)
    for i in range(n_w):
        x0, y0 = verts_xy[i]
        x1, y1 = verts_xy[(i + 1) % n_w]
        if ceil_observed and ceil_z is not None:
            top_z = ceil_z
        elif i < len(walls):
            top_z = max(floor_z + 0.1, float(walls[i]["z_max_m"]))
        else:
            top_z = floor_z + 1.0

        b0 = add_vertex(x0, y0, floor_z)
        b1 = add_vertex(x1, y1, floor_z)
        t1 = add_vertex(x1, y1, top_z)
        t0 = add_vertex(x0, y0, top_z)
        faces_by_group["walls"].append((b0, b1, t1))
        faces_by_group["walls"].append((b0, t1, t0))

    # 3. Ceiling polygon ONLY when ceiling was actually observed
    if ceil_observed and ceil_z is not None:
        ceil_v_ids = [add_vertex(x, y, ceil_z) for x, y in verts_xy]
        for i0, i1, i2 in floor_tris:
            # Flip winding so ceiling normal points downward (-Z)
            faces_by_group["ceiling"].append((ceil_v_ids[i0], ceil_v_ids[i2], ceil_v_ids[i1]))

    lines = [
        "# RoomScan AI - Structural Surface Shell (T006 Baseline)",
        f"# Scene: {structure['scene_id']} | Run: {structure['run_id']}",
        "# Coordinate system: right_handed_z_up_gravity_aligned, floor=X/Y, unit=meters",
        f"# Status: {structure['status']} | Ceiling observed: {ceil_observed}",
        "# Note: Surface shell from supported planes (not guaranteed watertight construction solid).",
        "",
    ]

    for vx, vy, vz in vertices:
        lines.append(f"v {vx:.6f} {vy:.6f} {vz:.6f}")
    lines.append("")

    total_faces = 0
    for grp_name, grp_faces in faces_by_group.items():
        if not grp_faces:
            continue
        lines.append(f"g {grp_name}")
        for f0, f1, f2 in grp_faces:
            lines.append(f"f {f0} {f1} {f2}")
            total_faces += 1
        lines.append("")

    with open(output_obj_path, "w", encoding="utf-8") as fp:
        fp.write("\n".join(lines))

    return {
        "obj_path": output_obj_path,
        "vertices_count": len(vertices),
        "faces_count": total_faces,
        "ceiling_included": ceil_observed,
    }
