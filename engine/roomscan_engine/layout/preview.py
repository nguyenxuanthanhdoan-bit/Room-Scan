"""
Diagnostic multi-view previews for M3 Room Structure extraction:
1) preview_room_structure.png: 3D labeled scene, side elevation (floor/ceiling/rejected furniture),
   and equal-aspect X/Y top-down footprint distinguishing observed_wall vs inferred_intersection vs unknown_gap.
2) preview_roi_overlay.png: ROI spatial filter overlay showing included vs excluded points.
"""

from typing import Any, Dict, Optional
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle


WALL_PALETTE = [
    "#1f77b4", "#ff7f0e", "#9467bd", "#8c564b",
    "#e377c2", "#17becf", "#bcbd22", "#d62728",
]


def render_room_structure_preview(
    points_roi: np.ndarray,
    floor_idx: np.ndarray,
    ceiling_idx: np.ndarray,
    walls: list,
    structure: Dict[str, Any],
    output_png_path: str,
    seed: int = 42,
) -> None:
    rng = np.random.default_rng(seed)

    fig = plt.figure(figsize=(18, 6), dpi=130)
    fig.patch.set_facecolor("white")

    # -------------------------------------------------------------------------
    # Panel 1: 3D Labeled Scene + Extracted Wireframe
    # -------------------------------------------------------------------------
    ax3d = fig.add_subplot(1, 3, 1, projection="3d")
    n_pts = len(points_roi)
    bg_step = max(1, n_pts // 12000)
    bg_pts = points_roi[::bg_step]
    ax3d.scatter(bg_pts[:, 0], bg_pts[:, 1], bg_pts[:, 2], c="#cccccc", s=1.0, alpha=0.35, label="Other / Furniture")

    if len(floor_idx) > 0:
        f_pts = points_roi[floor_idx]
        f_sub = f_pts[::max(1, len(f_pts) // 4000)]
        ax3d.scatter(f_sub[:, 0], f_sub[:, 1], f_sub[:, 2], c="#2ca02c", s=2.0, alpha=0.65, label="Floor")

    if len(ceiling_idx) > 0:
        c_pts = points_roi[ceiling_idx]
        c_sub = c_pts[::max(1, len(c_pts) // 3500)]
        ax3d.scatter(c_sub[:, 0], c_sub[:, 1], c_sub[:, 2], c="#00bcd4", s=2.0, alpha=0.55, label="Ceiling")

    for i, w in enumerate(walls):
        w_pts = w["points"]
        w_sub = w_pts[::max(1, len(w_pts) // 2500)]
        col = WALL_PALETTE[i % len(WALL_PALETTE)]
        ax3d.scatter(w_sub[:, 0], w_sub[:, 1], w_sub[:, 2], c=col, s=2.0, alpha=0.7, label=w["wall_id"])

    # Overlay closed footprint base & top wireframe if valid
    fp = structure["footprint"]
    floor_z = structure["dimensions"]["floor_elevation_z_m"]
    ceil_z = structure["dimensions"]["ceiling_elevation_z_m"]
    if fp["is_closed"] and floor_z is not None and len(fp["vertices_xy"]) >= 3:
        vx = [v[0] for v in fp["vertices_xy"]] + [fp["vertices_xy"][0][0]]
        vy = [v[1] for v in fp["vertices_xy"]] + [fp["vertices_xy"][0][1]]
        vz_bot = [floor_z] * len(vx)
        ax3d.plot(vx, vy, vz_bot, color="black", linewidth=2.0, label="Footprint")
        if ceil_z is not None:
            vz_top = [ceil_z] * len(vx)
            ax3d.plot(vx, vy, vz_top, color="black", linewidth=1.5, linestyle="--")

    ax3d.set_title("3D Scene & Labeled Planes", fontsize=11, fontweight="bold")
    ax3d.set_xlabel("X (m)")
    ax3d.set_ylabel("Y (m)")
    ax3d.set_zlabel("Z (m)")
    ax3d.view_init(elev=26, azim=-55)
    ax3d.legend(loc="upper right", fontsize=7, markerscale=2.5)

    # -------------------------------------------------------------------------
    # Panel 2: Side Elevation Profile (Floor / Ceiling / Rejected Furniture)
    # -------------------------------------------------------------------------
    ax_elev = fig.add_subplot(1, 3, 2)
    ax_elev.scatter(bg_pts[:, 0], bg_pts[:, 2], c="#bbbbbb", s=1.5, alpha=0.35, label="Unassigned / Furniture")
    if len(floor_idx) > 0:
        f_pts = points_roi[floor_idx]
        f_sub = f_pts[::max(1, len(f_pts) // 3000)]
        ax_elev.scatter(f_sub[:, 0], f_sub[:, 2], c="#2ca02c", s=2.0, alpha=0.6, label="Floor")
        ax_elev.axhline(floor_z, color="#2ca02c", linestyle="-", linewidth=1.5, label=f"Floor Z={floor_z:.2f}m")

    if ceil_z is not None:
        c_pts = points_roi[ceiling_idx]
        c_sub = c_pts[::max(1, len(c_pts) // 3000)]
        ax_elev.scatter(c_sub[:, 0], c_sub[:, 2], c="#00bcd4", s=2.0, alpha=0.55, label="Ceiling")
        ax_elev.axhline(ceil_z, color="#00bcd4", linestyle="--", linewidth=1.5, label=f"Ceiling Z={ceil_z:.2f}m")
    else:
        ax_elev.text(
            0.03, 0.94, "Ceiling: UNKNOWN (not observed)",
            transform=ax_elev.transAxes, color="#d62728", fontsize=9, fontweight="bold",
            bbox=dict(boxstyle="round", facecolor="#fff5f5", edgecolor="#d62728", alpha=0.9),
        )

    # Mark rejected horizontal candidates (tables, beds, counters)
    rej_h = [r for r in structure["rejected_candidates"] if "horizontal" in r.get("classification_guess", "")]
    for idx_r, r in enumerate(rej_h):
        cx, _, cz = r["centroid"]
        ax_elev.scatter([cx], [cz], c="#d62728", marker="x", s=55, linewidths=1.8,
                        label="Rejected horiz. (furniture)" if idx_r == 0 else None)

    ax_elev.set_title("Side Elevation (X vs Z-up)", fontsize=11, fontweight="bold")
    ax_elev.set_xlabel("X (m)")
    ax_elev.set_ylabel("Z (m)")
    ax_elev.grid(True, linestyle=":", alpha=0.5)
    ax_elev.legend(loc="lower right", fontsize=7.5)

    # -------------------------------------------------------------------------
    # Panel 3: Top-Down Footprint Plan (Equal Aspect Ratio X/Y)
    # -------------------------------------------------------------------------
    ax_top = fig.add_subplot(1, 3, 3)
    ax_top.scatter(bg_pts[:, 0], bg_pts[:, 1], c="#e0e0e0", s=1.0, alpha=0.35, label="Scene Points")
    if len(floor_idx) > 0:
        f_sub = points_roi[floor_idx][::max(1, len(floor_idx) // 3000)]
        ax_top.scatter(f_sub[:, 0], f_sub[:, 1], c="#d4f4dd", s=1.5, alpha=0.45, label="Floor Points")

    # Plot wall raw points gently
    for i, w in enumerate(walls):
        w_sub = w["points"][::max(1, len(w["points"]) // 1200)]
        col = WALL_PALETTE[i % len(WALL_PALETTE)]
        ax_top.scatter(w_sub[:, 0], w_sub[:, 1], c=col, s=1.5, alpha=0.35)

    # Plot segments distinguishing observed_wall vs inferred_intersection vs unknown_gap
    shown_labels = set()
    for seg in fp["segments"]:
        x0, y0 = seg["start_xy"]
        x1, y1 = seg["end_xy"]
        kind = seg["kind"]
        if kind == "observed_wall":
            lbl = "Observed Wall" if "obs" not in shown_labels else None
            shown_labels.add("obs")
            ax_top.plot([x0, x1], [y0, y1], color="#0b3d91", linewidth=3.0, solid_capstyle="round", label=lbl)
            mx, my = 0.5 * (x0 + x1), 0.5 * (y0 + y1)
            if seg.get("wall_id"):
                ax_top.text(mx, my, f"{seg['wall_id']}\n({seg['length_m']:.2f}m)", fontsize=7.5,
                            ha="center", va="center", bbox=dict(boxstyle="round,pad=0.15", fc="white", alpha=0.8, ec="#0b3d91"))
        elif kind == "inferred_intersection":
            lbl = "Inferred Corner Ext." if "inf" not in shown_labels else None
            shown_labels.add("inf")
            ax_top.plot([x0, x1], [y0, y1], color="#ff7f0e", linewidth=2.2, linestyle="--", label=lbl)
        elif kind == "unknown_gap":
            lbl = "Unknown Gap (Missing Wall)" if "gap" not in shown_labels else None
            shown_labels.add("gap")
            ax_top.plot([x0, x1], [y0, y1], color="#d62728", linewidth=2.5, linestyle=":", label=lbl)
            mx, my = 0.5 * (x0 + x1), 0.5 * (y0 + y1)
            ax_top.text(mx, my, f"UNKNOWN GAP\n{seg['length_m']:.2f}m", fontsize=7.5, color="#d62728",
                        ha="center", va="center", bbox=dict(boxstyle="round,pad=0.15", fc="#fff5f5", alpha=0.9, ec="#d62728"))

    if fp["is_closed"] and len(fp["vertices_xy"]) >= 3:
        vx = [v[0] for v in fp["vertices_xy"]]
        vy = [v[1] for v in fp["vertices_xy"]]
        ax_top.fill(vx, vy, color="#4caf50", alpha=0.10)
        ax_top.scatter(vx, vy, c="black", s=25, zorder=5)

    area_str = f"{fp['area_m2']:.2f} m2" if fp["area_m2"] is not None else "unknown"
    h_val = structure["dimensions"]["room_height_m"]
    h_str = f"{h_val:.2f} m" if h_val is not None else "unknown"
    ax_top.set_title(
        f"Top-Down Footprint (X/Y Equal Scale)\nStatus={structure['status']} | Area={area_str} | Height={h_str}",
        fontsize=10.5, fontweight="bold",
    )
    ax_top.set_xlabel("X (m)")
    ax_top.set_ylabel("Y (m)")
    ax_top.set_aspect("equal", adjustable="datalim")
    ax_top.grid(True, linestyle=":", alpha=0.5)
    ax_top.legend(loc="best", fontsize=7.5)

    fig.suptitle(
        f"RoomScan AI (M3) - Scene {structure['scene_id']} | Run {structure['run_id']} | Axes: Z-up, Floor X/Y (meters)",
        fontsize=12, fontweight="bold", y=0.99,
    )
    plt.tight_layout(rect=[0, 0, 1, 0.94])
    plt.savefig(output_png_path, dpi=140)
    plt.close(fig)


def render_roi_overlay_preview(
    points_in: np.ndarray,
    points_excluded: np.ndarray,
    roi_info: Dict[str, Any],
    scene_id: str,
    output_png_path: str,
) -> None:
    fig = plt.figure(figsize=(12, 5.5), dpi=130)
    fig.patch.set_facecolor("white")

    pts_in_sub = points_in[::max(1, len(points_in) // 10000)]
    pts_ex_sub = points_excluded[::max(1, len(points_excluded) // 10000)] if len(points_excluded) > 0 else np.empty((0, 3))

    # Top-Down XY
    ax_xy = fig.add_subplot(1, 2, 1)
    if len(pts_ex_sub) > 0:
        ax_xy.scatter(pts_ex_sub[:, 0], pts_ex_sub[:, 1], c="#d62728", s=1.2, alpha=0.35, label=f"Excluded ({len(points_excluded):,})")
    ax_xy.scatter(pts_in_sub[:, 0], pts_in_sub[:, 1], c="#1f77b4", s=1.5, alpha=0.55, label=f"In ROI ({len(points_in):,})")

    if roi_info["mode"] == "axis_aligned_box" and roi_info.get("config"):
        b = roi_info["config"]["bounds"]
        rect = Rectangle(
            (b["x_min"], b["y_min"]),
            b["x_max"] - b["x_min"],
            b["y_max"] - b["y_min"],
            linewidth=2.0, edgecolor="#2ca02c", facecolor="none", linestyle="--", label="ROI Box",
        )
        ax_xy.add_patch(rect)

    ax_xy.set_title("ROI Spatial Selection (Top-Down X/Y)", fontsize=11, fontweight="bold")
    ax_xy.set_xlabel("X (m)")
    ax_xy.set_ylabel("Y (m)")
    ax_xy.set_aspect("equal", adjustable="datalim")
    ax_xy.grid(True, linestyle=":", alpha=0.5)
    ax_xy.legend(loc="best", fontsize=8)

    # 3D Perspective
    ax3d = fig.add_subplot(1, 2, 2, projection="3d")
    if len(pts_ex_sub) > 0:
        ax3d.scatter(pts_ex_sub[:, 0], pts_ex_sub[:, 1], pts_ex_sub[:, 2], c="#d62728", s=1.0, alpha=0.25, label="Excluded")
    ax3d.scatter(pts_in_sub[:, 0], pts_in_sub[:, 1], pts_in_sub[:, 2], c="#1f77b4", s=1.2, alpha=0.5, label="In ROI")
    ax3d.set_title("ROI Selection (3D View)", fontsize=11, fontweight="bold")
    ax3d.set_xlabel("X (m)")
    ax3d.set_ylabel("Y (m)")
    ax3d.set_zlabel("Z (m)")
    ax3d.view_init(elev=25, azim=-55)
    ax3d.legend(loc="best", fontsize=8)

    fig.suptitle(f"ROI Overlay - Scene {scene_id} (Mode: {roi_info['mode']})", fontsize=12, fontweight="bold")
    plt.tight_layout(rect=[0, 0, 1, 0.94])
    plt.savefig(output_png_path, dpi=130)
    plt.close(fig)
