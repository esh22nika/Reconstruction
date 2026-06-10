#!/usr/bin/env python3
"""
run_pipeline.py  —  DynORecon Phase 2 Main Entry Point
=======================================================
Orchestrates the full pipeline in one command:

  Step 1: dyno_sam_reconstruction  (C++ binary)
  Step 2: package_sequence.py      (JSON → sequence.npz)
  Step 3: reprojection_sanity.py   (Phase 2A.25 validation)
  Step 4: validate_backprojection.py (Phase 2B dense cloud)

Usage:
  python run_pipeline.py \\
      --dataset_path <path/to/kitti/0004> \\
      --output_path  outputs              \\
      [--params_path dynosam/params]      \\
      [--dataset_id  4]                   \\
      [--max_frames  0]                   (0 = all)
      [--build_dir   build]               \\
      [--skip_extraction]                 (re-use existing dynosam_output.json)
      [--skip_packaging]                  (re-use existing sequence.npz)
      [--skip_reprojection]               \\
      [--skip_backprojection]             \\
      [--no_vis]                          \\
      [--dry_run]                         (print commands only)

Outputs:
  outputs/
  ├── dynosam_output.json
  ├── sequence.npz
  ├── schema_version.txt
  ├── reprojection_debug.png
  ├── reprojection_stats.json
  ├── static_cloud.ply
  ├── dynamic_objects/
  │   └── <frame>_<obj>.ply
  └── logs/
      ├── step1_extraction.log
      ├── step2_packaging.log
      ├── step3_reprojection.log
      └── step4_backprojection.log
"""

import argparse
import logging
import shutil
import subprocess
import sys
import time
from pathlib import Path

log = logging.getLogger("run_pipeline")
logging.basicConfig(
    level=logging.INFO,
    format="[%(asctime)s] [%(levelname)s] %(message)s",
    datefmt="%H:%M:%S",
)


# ─────────────────────────────────────────────────────────────────────────────
# Run helpers
# ─────────────────────────────────────────────────────────────────────────────
def run_cmd(cmd: list[str], log_file: Path | None = None,
            dry_run: bool = False, step: str = "?") -> int:
    """Run a subprocess, tee output to a log file and the terminal."""
    cmd_str = " ".join(str(c) for c in cmd)
    log.info("[%s] $ %s", step, cmd_str)

    if dry_run:
        log.info("[%s] (dry-run, not executed)", step)
        return 0

    if log_file:
        log_file.parent.mkdir(parents=True, exist_ok=True)
        fh = open(log_file, "w")
    else:
        fh = None

    t0 = time.monotonic()
    proc = subprocess.Popen(
        cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True
    )
    for line in proc.stdout:
        print(line, end="")
        if fh:
            fh.write(line)
    proc.wait()
    if fh:
        fh.close()

    elapsed = time.monotonic() - t0
    rc = proc.returncode
    level = logging.INFO if rc == 0 else logging.ERROR
    log.log(level, "[%s] Exit=%d  elapsed=%.1fs", step, rc, elapsed)
    return rc


def fail(msg: str) -> None:
    log.error(msg)
    sys.exit(1)


# ─────────────────────────────────────────────────────────────────────────────
# Binary / script discovery
# ─────────────────────────────────────────────────────────────────────────────
def find_binary(name: str, build_dir: Path) -> Path | None:
    """Search for a compiled binary in common build subdirectories."""
    for pattern in [
        build_dir / "dynosam" / name,
        build_dir / name,
        build_dir / "lib" / "dynosam" / name,
    ]:
        if pattern.exists():
            return pattern
    # Also check PATH
    which = shutil.which(name)
    if which:
        return Path(which)
    return None


def script_path(filename: str, repo_root: Path) -> Path:
    p = repo_root / filename
    if p.exists():
        return p
    fail(f"Required script not found: {p}")


# ─────────────────────────────────────────────────────────────────────────────
# main
# ─────────────────────────────────────────────────────────────────────────────
def main() -> int:
    parser = argparse.ArgumentParser(
        description="DynORecon Phase 2 pipeline orchestrator",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__,
    )
    parser.add_argument("--dataset_path",  required=True,
                        help="Path to KITTI sequence folder (e.g. /data/kitti/0004)")
    parser.add_argument("--output_path",   default="outputs",
                        help="Base output directory (default: outputs)")
    parser.add_argument("--params_path",   default="dynosam/params",
                        help="Path to DynOSAM params folder")
    parser.add_argument("--dataset_id",    type=int, default=4,
                        help="KITTI sequence id for intrinsics fallback")
    parser.add_argument("--max_frames",    type=int, default=0,
                        help="Max frames to process (0 = all)")
    parser.add_argument("--build_dir",     default="build",
                        help="CMake build directory (default: build)")
    # Step skips
    parser.add_argument("--skip_extraction",    action="store_true")
    parser.add_argument("--skip_packaging",     action="store_true")
    parser.add_argument("--skip_reprojection",  action="store_true")
    parser.add_argument("--skip_backprojection", action="store_true")
    parser.add_argument("--no_vis",             action="store_true",
                        help="Disable Open3D interactive viewer")
    parser.add_argument("--dry_run",            action="store_true",
                        help="Print commands without executing them")
    args = parser.parse_args()

    # Resolve paths relative to CWD (so this script works from any directory)
    repo_root   = Path(__file__).resolve().parent
    dataset_path = Path(args.dataset_path).resolve()
    output_path  = Path(args.output_path).resolve()
    params_path  = (repo_root / args.params_path).resolve() \
                   if not Path(args.params_path).is_absolute() else Path(args.params_path)
    build_dir    = (repo_root / args.build_dir).resolve() \
                   if not Path(args.build_dir).is_absolute() else Path(args.build_dir)
    logs_dir     = output_path / "logs"

    log.info("═" * 60)
    log.info("  DynORecon Phase 2 Pipeline")
    log.info("  dataset_path : %s", dataset_path)
    log.info("  output_path  : %s", output_path)
    log.info("  params_path  : %s", params_path)
    log.info("  build_dir    : %s", build_dir)
    log.info("  max_frames   : %s", args.max_frames or "all")
    log.info("═" * 60)

    python = sys.executable

    # ── STEP 1: C++ Extraction ────────────────────────────────────────
    json_out = output_path / "dynosam_output.json"

    if not args.skip_extraction:
        log.info("──────────────────────────────────────────────────────────")
        log.info("STEP 1: DynOSAM signal extraction (C++)")
        log.info("──────────────────────────────────────────────────────────")

        binary = find_binary("dyno_sam_reconstruction", build_dir)
        if binary is None:
            fail(
                f"dyno_sam_reconstruction binary not found in {build_dir}.\n"
                "Run:  bash build.sh\n"
                "Then retry this script."
            )

        cmd = [
            str(binary),
            f"--dataset_path={dataset_path}",
            f"--params_path={params_path}",
            f"--output_path={output_path}",
        ]
        if args.max_frames > 0:
            cmd.append(f"--max_frames={args.max_frames}")

        rc = run_cmd(cmd, logs_dir / "step1_extraction.log", args.dry_run, "STEP1")
        if rc != 0:
            fail(f"STEP 1 FAILED (exit={rc}). Check {logs_dir}/step1_extraction.log")
    else:
        log.info("STEP 1: SKIPPED (--skip_extraction)")
        if not args.dry_run and not json_out.exists():
            fail(f"dynosam_output.json not found at {json_out}. "
                 "Cannot skip extraction without it.")

    # ── STEP 2: Package Sequence ──────────────────────────────────────
    npz_out = output_path / "sequence.npz"

    if not args.skip_packaging:
        log.info("──────────────────────────────────────────────────────────")
        log.info("STEP 2: Package sequence (JSON → NPZ)")
        log.info("──────────────────────────────────────────────────────────")

        pkg_script = script_path("package_sequence.py", repo_root)
        cmd = [
            python, str(pkg_script),
            "--input",  str(json_out),
            "--output", str(npz_out),
        ]
        rc = run_cmd(cmd, logs_dir / "step2_packaging.log", args.dry_run, "STEP2")
        if rc != 0:
            fail(f"STEP 2 FAILED (exit={rc}). Check {logs_dir}/step2_packaging.log")
    else:
        log.info("STEP 2: SKIPPED (--skip_packaging)")
        if not args.dry_run and not npz_out.exists():
            fail(f"sequence.npz not found at {npz_out}. "
                 "Cannot skip packaging without it.")

    # ── STEP 3: Reprojection Sanity ───────────────────────────────────
    if not args.skip_reprojection:
        log.info("──────────────────────────────────────────────────────────")
        log.info("STEP 3: Reprojection sanity validation (Phase 2A.25)")
        log.info("──────────────────────────────────────────────────────────")

        rep_script = script_path("reprojection_sanity.py", repo_root)
        cmd = [
            python, str(rep_script),
            "--sequence",    str(npz_out),
            "--params_path", str(params_path),
            "--output_path", str(output_path),
            "--dataset_id",  str(args.dataset_id),
            "--max_frames",  str(max(args.max_frames, 20) if args.max_frames else 20),
        ]
        rc = run_cmd(cmd, logs_dir / "step3_reprojection.log", args.dry_run, "STEP3")
        if rc != 0:
            log.warning("STEP 3 returned non-zero (exit=%d). "
                        "Reprojection sanity check may have issues. Continuing...", rc)
    else:
        log.info("STEP 3: SKIPPED (--skip_reprojection)")

    # ── STEP 4: Backprojection Validation ────────────────────────────
    if not args.skip_backprojection:
        log.info("──────────────────────────────────────────────────────────")
        log.info("STEP 4: Dense backprojection validation (Phase 2B)")
        log.info("──────────────────────────────────────────────────────────")

        bp_script = script_path("validate_backprojection.py", repo_root)
        cmd = [
            python, str(bp_script),
            "--sequence",     str(npz_out),
            "--dataset_path", str(dataset_path),
            "--params_path",  str(params_path),
            "--output_path",  str(output_path),
            "--dataset_id",   str(args.dataset_id),
            "--max_frames",   str(args.max_frames or 10),
        ]
        if args.no_vis:
            cmd.append("--no_vis")

        rc = run_cmd(cmd, logs_dir / "step4_backprojection.log",
                     args.dry_run, "STEP4")
        if rc != 0:
            log.warning("STEP 4 returned non-zero (exit=%d). "
                        "Backprojection validation may have issues.", rc)
    else:
        log.info("STEP 4: SKIPPED (--skip_backprojection)")

    # ── Summary ───────────────────────────────────────────────────────
    log.info("═" * 60)
    log.info("  Phase 2 Pipeline COMPLETE")
    log.info("  Outputs in: %s", output_path)
    log.info("")
    log.info("  Key files:")
    for name in [
        "dynosam_output.json", "sequence.npz",
        "reprojection_debug.png", "reprojection_stats.json",
        "static_cloud.ply", "backprojection_stats.json",
    ]:
        p = output_path / name
        status = "✓" if p.exists() else "✗ (missing)"
        log.info("    %s %s", status, p)
    log.info("  Logs: %s", logs_dir)
    log.info("═" * 60)
    return 0


if __name__ == "__main__":
    sys.exit(main())
