"""Render preview PNGs of the generated STLs (matplotlib, no GPU needed)."""
import os, sys
import numpy as np, trimesh, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "out")

def render(stl, png, elev=30, azim=-60, color="#3a3a3a", title=None):
    m = trimesh.load(os.path.join(OUT, stl))
    m = m.simplify_quadric_decimation(face_count=40000) if len(m.faces) > 60000 else m
    fig = plt.figure(figsize=(8, 7), dpi=130)
    ax = fig.add_subplot(111, projection="3d")
    tris = m.vertices[m.faces]
    n = m.face_normals
    light = np.array([0.4, -0.5, 0.8]); light /= np.linalg.norm(light)
    shade = 0.35 + 0.65 * np.clip(n @ light, 0, 1)
    base = np.array(matplotlib.colors.to_rgb(color))
    fc = np.clip(base[None, :] * shade[:, None] + 0.15, 0, 1)
    pc = Poly3DCollection(tris, facecolors=fc, edgecolors="none", linewidths=0)
    ax.add_collection3d(pc)
    b = m.bounds; c = b.mean(axis=0); r = (b[1] - b[0]).max() / 2
    ax.set_xlim(c[0]-r, c[0]+r); ax.set_ylim(c[1]-r, c[1]+r); ax.set_zlim(c[2]-r, c[2]+r)
    ax.view_init(elev=elev, azim=azim); ax.set_box_aspect((1, 1, 1)); ax.set_axis_off()
    if title: ax.set_title(title, fontsize=13)
    plt.tight_layout(); plt.savefig(os.path.join(OUT, png), facecolor="white"); plt.close()

def section_duct(png):
    """Cut-away of the duct wall: shows the base band, the thin wall and the hollow lip."""
    import sys as _s
    _s.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import drone_frame as F
    ri = F.P["duct_id"] / 2
    m = trimesh.load(os.path.join(OUT, "duct.stl"))
    sec = m.section(plane_origin=[0, 0, 0], plane_normal=[0, 1, 0])
    fig, ax = plt.subplots(figsize=(4.2, 6), dpi=140)
    for ent in sec.discrete:
        xs, zs = ent[:, 0], ent[:, 2]
        if xs.mean() > 0:
            ax.fill(xs - ri, zs, color="#e07b22", alpha=0.9, lw=0)
            ax.plot(xs - ri, zs, color="#7a3c0a", lw=1)
    ax.axvline(0, color="#888", lw=0.8, ls="--")
    ax.text(0.15, 1.0, "bore (prop side)", rotation=90, fontsize=8, color="#666", va="bottom")
    ax.set_aspect("equal"); ax.set_xlim(-1.5, 5); ax.set_ylim(-0.5, F.P["duct_h"] + 0.8)
    ax.set_xlabel("mm out from the bore"); ax.set_ylabel("mm up from the plate")
    ax.set_title("Duct wall cross-section", fontsize=11)
    for z, label in ((1.2, "base band 1.2 x 2.5"), (10, "wall 0.8"), (F.P["duct_h"] - 1.6, "hollow lip")):
        ax.text(3.4, z, label, fontsize=8, va="center")
    plt.tight_layout(); plt.savefig(os.path.join(OUT, png), facecolor="white"); plt.close()


if __name__ == "__main__":
    render("assembly.stl", "preview_assembly_iso.png", 28, -55, "#5a6470", "Frame v0.5 — assembly (front = +X)")
    render("assembly.stl", "preview_assembly_side.png", 0, -90, "#5a6470", "Frame v0.5 — side view")
    render("main_plate.stl", "preview_main_plate_top.png", 90, -90, "#2e2e2e", "Main plate v0.5 — top")
    render("main_plate.stl", "preview_main_plate_bottom.png", -35, -50, "#2e2e2e", "Main plate v0.5 — underside (ribs / skids)")
    render("duct.stl", "preview_duct.png", 25, -60, "#e07b22", "Duct v0.5.1 (TPU) ×4")
    section_duct("preview_duct_section.png")
    render("camera_mount_tilt20.stl", "preview_camera_mount_tilt20.png", 10, -80, "#c92a2a", "Camera mount — 20° variant")
    render("flow_mount.stl", "preview_flow_mount.png", -35, -60, "#2f9e44", "Flow + LED mount (TPU) — from below")
    render("battery_pad.stl", "preview_battery_pad.png", 40, -60, "#444444", "Battery pad (TPU) — stop sets battery position")
    render("top_deck.stl", "preview_top_deck.png", 90, -90, "#2e2e2e", "Top deck v0.5")
    render("duct.stl", "preview_duct_notch.png", 8, 0, "#e07b22", "Duct — wire notch at the bottom (toward center)")
