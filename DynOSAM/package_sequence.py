#!/usr/bin/env python3
"""
package_sequence.py  —  Phase 2A: Serialise DynOSAM JSON → sequence.npz
=========================================================================
Reads the JSON produced by dyno_sam_reconstruction and emits a single,
locked-schema NPZ archive suitable for downstream Python processing.

Schema (all arrays stored as numpy arrays inside the .npz):
────────────────────────────────────────────────────────────
  frame_ids        : int64   [N]           frame indices
  timestamps       : float64 [N]           seconds
  T_world_camera   : float64 [N, 4, 4]    camera poses (SE3)
  camera_pose_hist : float64 [N, K, 4, 4] full pose history per frame
                                           (K = max history len; padded with NaN)
  object_ids       : int32   [N, M]        object ids per frame (–1 = absent)
                                           (M = max objects per frame)
  object_poses     : float64 [N, M, 4, 4] object poses (SE3); NaN where absent
  object_motions   : float64 [N, M, 4, 4] frame-to-frame motions; NaN where absent
  static_lmk_ids   : int64   [L_s]        tracklet ids for static landmarks
  static_lmk_xyz   : float64 [L_s, 3]    last-seen world position
  dynamic_lmk_ids  : int64   [L_d]        tracklet ids for dynamic landmarks
  dynamic_lmk_xyz  : float64 [L_d, 3]    last-seen world position

  schema_version   : stored as metadata in `schema_version.txt` inside npz

Usage:
  python package_sequence.py \\
      --input  outputs/dynosam_output.json \\
      --output outputs/sequence.npz

Optional flags:
  --max_objects    <M>   Max objects per frame to allocate (default: auto-detect)
  --max_hist       <K>   Max camera pose history entries   (default: auto-detect)
  --verbose              Print per-frame progress

Schema version: 2
"""

import argparse
import json
import logging
import sys
from pathlib import Path

import numpy as np

SCHEMA_VERSION = 2
NAN44 = np.full((4, 4), np.nan, dtype=np.float64)
ID_ABSENT = -1

logging.basicConfig(
    level=logging.INFO,
    format="[%(levelname)s] %(message)s",
)
log = logging.getLogger(__name__)


# ─────────────────────────────────────────────────────────────────────────────
# Helpers
# ─────────────────────────────────────────────────────────────────────────────
def load_json(path: Path) -> dict:
    log.info("Loading JSON: %s", path)
    with open(path) as f:
        data = json.load(f)
    sv = data.get("schema_version", 1)
    if sv != SCHEMA_VERSION:
        log.warning(
            "JSON schema_version=%d, expected %d. Proceeding anyway.",
            sv, SCHEMA_VERSION,
        )
    log.info("Loaded %d frames from %s", data["total_frames"], data["dataset_path"])
    return data


def mat_from_list(mat_list) -> np.ndarray:
    """Convert a nested-list 4×4 to numpy float64 array."""
    return np.array(mat_list, dtype=np.float64)


def build_arrays(frames: list, max_objects: int, max_hist: int) -> dict:
    N = len(frames)
    M = max_objects
    K = max_hist

    frame_ids       = np.zeros(N, dtype=np.int64)
    timestamps      = np.zeros(N, dtype=np.float64)
    T_world_camera  = np.full((N, 4, 4), np.nan, dtype=np.float64)
    cam_pose_hist   = np.full((N, K, 4, 4), np.nan, dtype=np.float64)
    object_ids      = np.full((N, M), ID_ABSENT, dtype=np.int32)
    object_poses    = np.full((N, M, 4, 4), np.nan, dtype=np.float64)
    object_motions  = np.full((N, M, 4, 4), np.nan, dtype=np.float64)

    # Landmarks: collect into dicts then pack at the end
    static_lmk_dict  = {}   # tracklet_id -> xyz
    dynamic_lmk_dict = {}   # tracklet_id -> xyz

    for i, fr in enumerate(frames):
        frame_ids[i]      = int(fr["frame_id"])
        timestamps[i]     = float(fr["timestamp"])
        T_world_camera[i] = mat_from_list(fr["T_world_camera"])

        # Camera pose history
        hist = fr.get("camera_pose_history", [])
        for h_idx, hm in enumerate(hist[:K]):
            cam_pose_hist[i, h_idx] = mat_from_list(hm)

        # Object poses
        op = fr.get("object_poses", {})
        om = fr.get("object_motions", {})
        all_obj_ids = sorted(set(list(op.keys()) + list(om.keys())), key=int)
        for j_idx, oid_str in enumerate(all_obj_ids[:M]):
            oid = int(oid_str)
            object_ids[i, j_idx] = oid
            if oid_str in op:
                object_poses[i, j_idx]   = mat_from_list(op[oid_str])
            if oid_str in om:
                object_motions[i, j_idx] = mat_from_list(om[oid_str])

        # Landmarks (keep latest position)
        for tid_str, xyz in fr.get("static_landmarks", {}).items():
            static_lmk_dict[int(tid_str)] = np.array(xyz, dtype=np.float64)
        for tid_str, xyz in fr.get("dynamic_landmarks", {}).items():
            dynamic_lmk_dict[int(tid_str)] = np.array(xyz, dtype=np.float64)

    # Pack landmarks
    static_tids  = np.array(sorted(static_lmk_dict.keys()),  dtype=np.int64)
    dynamic_tids = np.array(sorted(dynamic_lmk_dict.keys()), dtype=np.int64)
    static_xyz  = np.stack([static_lmk_dict[t]  for t in static_tids.tolist()],  axis=0) \
                  if len(static_tids)  > 0 else np.empty((0, 3), dtype=np.float64)
    dynamic_xyz = np.stack([dynamic_lmk_dict[t] for t in dynamic_tids.tolist()], axis=0) \
                  if len(dynamic_tids) > 0 else np.empty((0, 3), dtype=np.float64)

    return {
        "frame_ids":       frame_ids,
        "timestamps":      timestamps,
        "T_world_camera":  T_world_camera,
        "camera_pose_hist": cam_pose_hist,
        "object_ids":      object_ids,
        "object_poses":    object_poses,
        "object_motions":  object_motions,
        "static_lmk_ids":  static_tids,
        "static_lmk_xyz":  static_xyz,
        "dynamic_lmk_ids": dynamic_tids,
        "dynamic_lmk_xyz": dynamic_xyz,
    }


def infer_max_objects(frames: list) -> int:
    mx = 0
    for fr in frames:
        n = len(set(list(fr.get("object_poses", {}).keys())
                    + list(fr.get("object_motions", {}).keys())))
        mx = max(mx, n)
    return max(mx, 1)


def infer_max_hist(frames: list) -> int:
    mx = 0
    for fr in frames:
        mx = max(mx, len(fr.get("camera_pose_history", [])))
    return max(mx, 1)


def print_summary(arrays: dict, out_path: Path) -> None:
    log.info("─" * 55)
    log.info("Sequence summary")
    log.info("─" * 55)
    for k, v in sorted(arrays.items()):
        log.info("  %-22s  shape=%-20s dtype=%s", k, str(v.shape), v.dtype)
    log.info("  Output: %s", out_path)
    log.info("─" * 55)


# ─────────────────────────────────────────────────────────────────────────────
# main
# ─────────────────────────────────────────────────────────────────────────────
def main() -> int:
    parser = argparse.ArgumentParser(
        description="Package DynOSAM JSON output → sequence.npz",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__,
    )
    parser.add_argument("--input",       required=True,  help="Path to dynosam_output.json")
    parser.add_argument("--output",      required=True,  help="Path for output sequence.npz")
    parser.add_argument("--max_objects", type=int, default=0,
                        help="Max objects per frame (0=auto-detect)")
    parser.add_argument("--max_hist",    type=int, default=0,
                        help="Max camera pose history per frame (0=auto-detect)")
    parser.add_argument("--verbose",     action="store_true",
                        help="Print per-frame progress")
    args = parser.parse_args()

    if args.verbose:
        logging.getLogger().setLevel(logging.DEBUG)

    in_path  = Path(args.input)
    out_path = Path(args.output)

    if not in_path.exists():
        log.error("Input file not found: %s", in_path)
        return 1

    # Load
    data   = load_json(in_path)
    frames = data.get("frames", [])
    if not frames:
        log.error("No frames found in input JSON.")
        return 1

    # Infer dims
    max_objects = args.max_objects if args.max_objects > 0 else infer_max_objects(frames)
    max_hist    = args.max_hist    if args.max_hist > 0    else infer_max_hist(frames)
    log.info("Dims: N=%d  M=%d (objects)  K=%d (hist)", len(frames), max_objects, max_hist)

    # Build arrays
    arrays = build_arrays(frames, max_objects, max_hist)

    # Print summary
    print_summary(arrays, out_path)

    # Write NPZ
    out_path.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(str(out_path), **arrays)
    # Write schema version as a companion text file
    (out_path.parent / "schema_version.txt").write_text(
        f"schema_version={SCHEMA_VERSION}\n"
        f"source={in_path.resolve()}\n"
        f"frames={len(frames)}\n"
        f"max_objects={max_objects}\n"
        f"max_hist={max_hist}\n"
    )

    log.info("Done. NPZ saved: %s", out_path)
    return 0


if __name__ == "__main__":
    sys.exit(main())
