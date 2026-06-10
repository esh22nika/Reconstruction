#!/usr/bin/env python3
"""
validate_backprojection.py  —  Phase 2B: Dense Backprojection Validation
=========================================================================
Reconstructs dense point clouds from depth images + sequence.npz poses,
separates static vs dynamic regions, applies verified transform chains,
and visualizes / saves .ply debug outputs.

Transform chain (verified):
  p_world = T_world_camera @ p_camera
  p_camera = backproject(u, v, depth, K)

Outputs:
  <output_path>/static_cloud.ply
  <output_path>/dynamic_objects/<frame_id>_<obj_id>.ply
  <output_path>/backprojection_stats.json

Usage:
  python validate_backprojection.py \\
      --sequence     outputs/sequence.npz \\
      --dataset_path /data/kitti/0004 \\
      --params_path  dynosam/params \\
      --output_path  outputs \\
      [--max_frames  10]   \\
      [--no_vis]           (skip Open3D interactive viewer)

Dependencies:
  numpy, open3d, opencv-python, pyyaml, matplotlib
"""

import argparse
import json
import logging
import sys
from pathlib import Path

import cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import yaml

log = logging.getLogger(__name__)
logging.basicConfig(level=logging.INFO, format="[%(levelname)s] %(message)s")

try:
    import open3d as o3d
    OPEN3D_AVAILABLE = True
except ImportError:
    log.warning("open3d not installed. .ply saving will use numpy fallback.")
    OPEN3D_AVAILABLE = False

SCHEMA_VERSION = 2


# ─────────────────────────────────────────────────────────────────────────────
# Intrinsics loading (same as reprojection_sanity.py)
# ─────────────────────────────────────────────────────────────────────────────
KITTI_INTRINSICS = {
    "seq00_13": {"fx": 721.5377, "fy": 721.5377, "cx": 609.5593, "cy": 172.8540,
                 "width": 1242, "height": 375},
    "seq18":    {"fx": 718.8560, "fy": 718.8560, "cx": 607.1928, "cy": 185.2157,
                 "width": 1238, "height": 374},
    "seq20":    {"fx": 718.8560, "fy": 718.8560, "cx": 607.1928, "cy": 185.2157,
                 "width": 1241, "height": 376},
}


def get_kitti_intrinsics(dataset_id: int) -> dict:
    if dataset_id <= 13:
        return KITTI_INTRINSICS["seq00_13"]
    if dataset_id == 18:
        return KITTI_INTRINSICS["seq18"]
    if dataset_id == 20:
        return KITTI_INTRINSICS["seq20"]
    raise ValueError(f"Unknown KITTI dataset id: {dataset_id}")


def load_intrinsics_yaml(params_path: Path) -> dict | None:
    yaml_file = params_path / "CameraParams.yaml"
    if not yaml_file.exists():
        return None
    with open(yaml_file) as f:
        cfg = yaml.safe_load(f)
    intr = cfg.get("camera_intrinsics", [])
    res  = cfg.get("resolution", [])
    if len(intr) >= 4 and len(res) >= 2:
        return {"fx": float(intr[0]), "fy": float(intr[1]),
                "cx": float(intr[2]), "cy": float(intr[3]),
                "width": int(res[0]), "height": int(res[1])}
    return None


def build_K(intr: dict) -> np.ndarray:
    K = np.eye(3, dtype=np.float64)
    K[0, 0] = intr["fx"]
    K[1, 1] = intr["fy"]
    K[0, 2] = intr["cx"]
    K[1, 2] = intr["cy"]
    return K


# ─────────────────────────────────────────────────────────────────────────────
# KITTI depth / RGB loading helpers
# ─────────────────────────────────────────────────────────────────────────────
def _fmt(idx: int) -> str:
    return f"{idx:06d}"


def load_depth(dataset_path: Path, frame_id: int) -> np.ndarray | None:
    """Load KITTI-style depth (disparity stored as uint16, scaled ×256)."""
    f = dataset_path / "depth" / f"{_fmt(frame_id)}.png"
    if not f.exists():
        return None
    raw = cv2.imread(str(f), cv2.IMREAD_UNCHANGED)
    if raw is None:
        return None
    return raw.astype(np.float64) / 256.0   # metres (approx)


def load_rgb(dataset_path: Path, frame_id: int) -> np.ndarray | None:
    f = dataset_path / "image_0" / f"{_fmt(frame_id)}.png"
    if not f.exists():
        return None
    return cv2.cvtColor(cv2.imread(str(f)), cv2.COLOR_BGR2RGB)


def load_motion_mask(dataset_path: Path, frame_id: int) -> np.ndarray | None:
    """Load instance/motion mask (each pixel = object_id, 0 = background)."""
    for sub in ["motion", "semantic"]:
        f = dataset_path / sub / f"{_fmt(frame_id)}.png"
        if f.exists():
            raw = cv2.imread(str(f), cv2.IMREAD_UNCHANGED)
            return raw.astype(np.int32) if raw is not None else None
    return None


# ─────────────────────────────────────────────────────────────────────────────
# Backprojection
# ─────────────────────────────────────────────────────────────────────────────
def backproject(depth: np.ndarray, K: np.ndarray,
                T_world_cam: np.ndarray,
                rgb: np.ndarray | None = None,
                mask: np.ndarray | None = None,
                depth_min: float = 0.5,
                depth_max: float = 80.0,
                step: int = 2
                ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """
    Backproject a depth image to a world-frame point cloud.

    Returns:
      pts_world  : (N, 3) float64 – world-frame 3D points
      colors     : (N, 3) uint8   – RGB colours (or zeros if no rgb)
      obj_ids    : (N,)   int32   – object id per point (0 = background)
    """
    h, w = depth.shape
    ys, xs = np.mgrid[0:h:step, 0:w:step]
    ys = ys.ravel()
    xs = xs.ravel()
    zs = depth[ys, xs]

    # Valid depth
    valid = (zs > depth_min) & (zs < depth_max) & np.isfinite(zs)
    ys, xs, zs = ys[valid], xs[valid], zs[valid]

    # Camera-frame
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    x_cam = (xs - cx) / fx * zs
    y_cam = (ys - cy) / fy * zs
    pts_cam = np.stack([x_cam, y_cam, zs, np.ones_like(zs)], axis=1)  # N×4

    # World-frame  ← verified transform chain: p_w = T_wc @ p_c
    pts_world = (T_world_cam @ pts_cam.T).T[:, :3]

    # Colours
    if rgb is not None:
        colors = rgb[ys, xs]   # N×3 uint8
    else:
        colors = np.zeros((len(pts_world), 3), dtype=np.uint8)

    # Object ids from mask
    if mask is not None:
        obj_ids = mask[ys, xs].astype(np.int32)
    else:
        obj_ids = np.zeros(len(pts_world), dtype=np.int32)

    return pts_world, colors, obj_ids


# ─────────────────────────────────────────────────────────────────────────────
# .ply I/O (Open3D or plain ASCII fallback)
# ─────────────────────────────────────────────────────────────────────────────
def save_ply(path: Path, pts: np.ndarray, colors: np.ndarray | None = None) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)

    if OPEN3D_AVAILABLE:
        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(pts.astype(np.float64))
        if colors is not None:
            pcd.colors = o3d.utility.Vector3dVector(
                (colors.astype(np.float64) / 255.0).clip(0, 1))
        o3d.io.write_point_cloud(str(path), pcd, write_ascii=False)
    else:
        # Minimal ASCII .ply
        n = len(pts)
        with open(path, "w") as f:
            f.write("ply\nformat ascii 1.0\n")
            f.write(f"element vertex {n}\n")
            f.write("property float x\nproperty float y\nproperty float z\n")
            if colors is not None:
                f.write("property uchar red\nproperty uchar green\nproperty uchar blue\n")
            f.write("end_header\n")
            for i in range(n):
                line = f"{pts[i,0]:.4f} {pts[i,1]:.4f} {pts[i,2]:.4f}"
                if colors is not None:
                    c = colors[i] if colors is not None else (128, 128, 128)
                    line += f" {int(c[0])} {int(c[1])} {int(c[2])}"
                f.write(line + "\n")
    log.info("Saved PLY: %s  (%d pts)", path, len(pts))


# ─────────────────────────────────────────────────────────────────────────────
# Visualize (optional, non-blocking)
# ─────────────────────────────────────────────────────────────────────────────
def visualize_pcds(static_pcd, dynamic_pcds: list, title: str = "Backprojection") -> None:
    if not OPEN3D_AVAILABLE:
        log.info("Open3D not available; skipping interactive visualization.")
        return
    geometries = []
    if static_pcd is not None:
        geometries.append(static_pcd)
    for pcd in dynamic_pcds:
        geometries.append(pcd)
    if not geometries:
        log.warning("No geometries to visualize.")
        return
    try:
        o3d.visualization.draw_geometries(
            geometries,
            window_name=title,
            width=1280, height=720,
            point_show_normal=False,
        )
    except Exception as ex:
        log.warning("Open3D visualisation failed (headless?): %s", ex)


# ─────────────────────────────────────────────────────────────────────────────
# main
# ─────────────────────────────────────────────────────────────────────────────
def main() -> int:
    parser = argparse.ArgumentParser(
        description="Phase 2B dense backprojection validation",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__,
    )
    parser.add_argument("--sequence",     required=True,
                        help="Path to sequence.npz")
    parser.add_argument("--dataset_path", required=True,
                        help="Path to KITTI sequence folder (e.g. /data/kitti/0004)")
    parser.add_argument("--params_path",  default="dynosam/params",
                        help="Path to DynOSAM params folder")
    parser.add_argument("--output_path",  default="outputs",
                        help="Output directory")
    parser.add_argument("--dataset_id",   type=int, default=4,
                        help="KITTI dataset id (fallback intrinsics)")
    parser.add_argument("--max_frames",   type=int, default=10,
                        help="Max frames to process (default: 10)")
    parser.add_argument("--depth_min",    type=float, default=0.5)
    parser.add_argument("--depth_max",    type=float, default=80.0)
    parser.add_argument("--step",         type=int, default=4,
                        help="Pixel stride for backprojection (larger = faster)")
    parser.add_argument("--no_vis",       action="store_true",
                        help="Skip Open3D interactive viewer")
    args = parser.parse_args()

    seq_path     = Path(args.sequence)
    dataset_path = Path(args.dataset_path)
    params_path  = Path(args.params_path)
    out_dir      = Path(args.output_path)

    if not seq_path.exists():
        log.error("sequence.npz not found: %s", seq_path)
        return 1
    if not dataset_path.exists():
        log.error("Dataset path not found: %s", dataset_path)
        return 1

    # Load NPZ
    log.info("Loading sequence: %s", seq_path)
    seq = dict(np.load(str(seq_path), allow_pickle=False))
    N = int(len(seq["frame_ids"]))
    log.info("Sequence: %d frames", N)

    # Load intrinsics
    intr = load_intrinsics_yaml(params_path)
    if intr is None:
        log.warning("Falling back to hard-coded KITTI intrinsics for seq %d",
                    args.dataset_id)
        intr = get_kitti_intrinsics(args.dataset_id)
    K = build_K(intr)
    log.info("Intrinsics: fx=%.2f fy=%.2f cx=%.2f cy=%.2f", intr["fx"], intr["fy"],
             intr["cx"], intr["cy"])

    # Accumulate
    all_static_pts  = []
    all_static_cols = []
    dynamic_pcds    = []       # (frame_id, obj_id, pts, cols)
    stats_frames    = []

    max_fr = min(args.max_frames, N)
    log.info("Processing %d frames...", max_fr)

    for i in range(max_fr):
        fid      = int(seq["frame_ids"][i])
        T_wc     = seq["T_world_camera"][i]
        ts       = float(seq["timestamps"][i])

        depth = load_depth(dataset_path, fid)
        rgb   = load_rgb(dataset_path, fid)
        mask  = load_motion_mask(dataset_path, fid)

        if depth is None:
            log.warning("  frame %d: depth image not found, skipping", fid)
            continue

        pts, colors, obj_ids = backproject(
            depth, K, T_wc, rgb, mask,
            depth_min=args.depth_min, depth_max=args.depth_max, step=args.step)

        n_total = len(pts)
        static_mask  = obj_ids == 0
        dynamic_mask = ~static_mask

        static_pts  = pts[static_mask]
        static_cols = colors[static_mask]
        all_static_pts.append(static_pts)
        all_static_cols.append(static_cols)

        # Per-object dynamic clouds
        unique_dyn_ids = np.unique(obj_ids[dynamic_mask]) if dynamic_mask.any() else []
        for oid in unique_dyn_ids:
            omask = obj_ids == oid
            dynamic_pcds.append((fid, int(oid), pts[omask], colors[omask]))

        log.info("  frame %4d  ts=%.3f  pts=%d  static=%d  dynamic=%d",
                 fid, ts, n_total, static_mask.sum(), dynamic_mask.sum())
        stats_frames.append({
            "frame_id": fid,
            "timestamp": ts,
            "n_total": int(n_total),
            "n_static": int(static_mask.sum()),
            "n_dynamic": int(dynamic_mask.sum()),
        })

    # Merge and save static cloud
    out_dir.mkdir(parents=True, exist_ok=True)
    if all_static_pts:
        merged_pts  = np.concatenate(all_static_pts, axis=0)
        merged_cols = np.concatenate(all_static_cols, axis=0)
        save_ply(out_dir / "static_cloud.ply", merged_pts, merged_cols)
    else:
        log.warning("No static points accumulated.")

    # Save dynamic object clouds
    dyn_out = out_dir / "dynamic_objects"
    dyn_out.mkdir(parents=True, exist_ok=True)
    for fid, oid, pts, cols in dynamic_pcds:
        ply_path = dyn_out / f"{fid:06d}_{oid}.ply"
        save_ply(ply_path, pts, cols)

    # Save stats
    stats = {
        "schema_version": SCHEMA_VERSION,
        "dataset_path":   str(dataset_path),
        "sequence":       str(seq_path),
        "intrinsics":     intr,
        "depth_range":    [args.depth_min, args.depth_max],
        "step":           args.step,
        "max_frames":     max_fr,
        "frames":         stats_frames,
        "dynamic_clouds": len(dynamic_pcds),
    }
    stats_file = out_dir / "backprojection_stats.json"
    with open(stats_file, "w") as f:
        json.dump(stats, f, indent=2)
    log.info("Stats saved: %s", stats_file)

    # Optional Open3D visualisation
    if not args.no_vis and OPEN3D_AVAILABLE and all_static_pts:
        static_o3d = o3d.geometry.PointCloud()
        static_o3d.points = o3d.utility.Vector3dVector(merged_pts)
        static_o3d.colors = o3d.utility.Vector3dVector(
            (merged_cols.astype(np.float64) / 255.0).clip(0, 1))

        dyn_o3d_list = []
        for fid, oid, pts, cols in dynamic_pcds[:20]:  # limit to 20 for display
            pcd = o3d.geometry.PointCloud()
            pcd.points = o3d.utility.Vector3dVector(pts)
            pcd.paint_uniform_color(np.random.rand(3))
            dyn_o3d_list.append(pcd)

        visualize_pcds(static_o3d, dyn_o3d_list, "Phase 2B Backprojection")

    log.info("═" * 55)
    log.info("Backprojection Validation Summary")
    log.info("  Frames processed : %d", len(stats_frames))
    if stats_frames:
        total_pts = sum(s["n_total"] for s in stats_frames)
        total_st  = sum(s["n_static"] for s in stats_frames)
        total_dyn = sum(s["n_dynamic"] for s in stats_frames)
        log.info("  Total points     : %d", total_pts)
        log.info("  Static           : %d (%.1f%%)", total_st, 100*total_st/max(total_pts,1))
        log.info("  Dynamic          : %d (%.1f%%)", total_dyn, 100*total_dyn/max(total_pts,1))
    log.info("  static_cloud.ply : %s", out_dir / "static_cloud.ply")
    log.info("  dynamic_objects/ : %s", dyn_out)
    log.info("  Stats JSON       : %s", stats_file)
    log.info("═" * 55)
    return 0


if __name__ == "__main__":
    sys.exit(main())
