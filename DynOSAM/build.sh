#!/usr/bin/env bash
# =============================================================================
# build.sh  —  DynOSAM/DynORecon Build Script (Portable, No-SUDO, Conda-aware)
# =============================================================================
# Detects the active conda environment and uses its prefix as CMAKE_PREFIX_PATH
# so that all conda-installed C++ deps (OpenCV, GTSAM, PCL, Eigen, etc.) are
# found automatically.
#
# Builds ONLY the required targets:
#   - dynosam (original feature-tracker entry point)
#   - dyno_sam_reconstruction  (Phase 2 JSON extraction binary)
#
# Usage:
#   bash build.sh                   # configure + build (default)
#   bash build.sh --configure-only  # cmake configure only
#   bash build.sh --build-only      # cmake build only (skip configure)
#   bash build.sh --jobs 4          # override parallel job count
#   bash build.sh --debug           # build Debug instead of Release
#   bash build.sh --clean           # remove build dir first
# =============================================================================
set -euo pipefail
IFS=$'\n\t'

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${SCRIPT_DIR}"

# ─────────────────────────────────────────────────────────────────────────────
# Defaults
# ─────────────────────────────────────────────────────────────────────────────
BUILD_DIR="${SCRIPT_DIR}/build"
BUILD_TYPE="Release"
JOBS="$(nproc)"
CONFIGURE_ONLY=0
BUILD_ONLY=0
CLEAN=0

# Parse arguments
while [[ $# -gt 0 ]]; do
  case "$1" in
    --configure-only) CONFIGURE_ONLY=1; shift ;;
    --build-only)     BUILD_ONLY=1;     shift ;;
    --jobs)           JOBS="$2";        shift 2 ;;
    --debug)          BUILD_TYPE="Debug"; shift ;;
    --clean)          CLEAN=1;          shift ;;
    *) echo "Unknown argument: $1"; exit 1 ;;
  esac
done

# ─────────────────────────────────────────────────────────────────────────────
# Utilities
# ─────────────────────────────────────────────────────────────────────────────
log()  { echo -e "\033[1;36m[build]\033[0m $*"; }
ok()   { echo -e "\033[1;32m[  OK ]\033[0m $*"; }
warn() { echo -e "\033[1;33m[ WARN]\033[0m $*"; }
err()  { echo -e "\033[1;31m[ERROR]\033[0m $*" >&2; }

# ─────────────────────────────────────────────────────────────────────────────
# [ENV] Detect conda prefix → CMAKE_PREFIX_PATH
# ─────────────────────────────────────────────────────────────────────────────
log ""
log "[ENV] Detecting build environment..."

CONDA_PREFIX_EXTRA=""
if [[ -n "${CONDA_PREFIX:-}" ]]; then
  CONDA_PREFIX_EXTRA="${CONDA_PREFIX}"
  ok "  Conda env detected: ${CONDA_PREFIX}"
elif command -v conda &>/dev/null; then
  CONDA_BASE=$(conda info --base 2>/dev/null || true)
  warn "  No conda env activated. Consider: conda activate dynosam"
  warn "  Will try conda base: ${CONDA_BASE}"
  CONDA_PREFIX_EXTRA="${CONDA_BASE}"
else
  warn "  No conda detected. CMake will use system paths only."
fi

# Assemble CMAKE_PREFIX_PATH
EXTRA_PREFIX_PATH=""
if [[ -n "${CONDA_PREFIX_EXTRA}" ]]; then
  EXTRA_PREFIX_PATH="${CONDA_PREFIX_EXTRA};${CONDA_PREFIX_EXTRA}/lib/cmake;${CONDA_PREFIX_EXTRA}/share"
fi

# Also add /usr/local (for any source-installed deps)
EXTRA_PREFIX_PATH="/usr/local;${EXTRA_PREFIX_PATH}"

# ─────────────────────────────────────────────────────────────────────────────
# [CLEAN] Optional clean
# ─────────────────────────────────────────────────────────────────────────────
if [[ "${CLEAN}" == "1" ]]; then
  log "[CLEAN] Removing build directory: ${BUILD_DIR}"
  rm -rf "${BUILD_DIR}"
  ok "[CLEAN] Done."
fi

# ─────────────────────────────────────────────────────────────────────────────
# [STEP 1] CMake Configure
# ─────────────────────────────────────────────────────────────────────────────
if [[ "${BUILD_ONLY}" == "0" ]]; then
  log ""
  log "══════════════════════════════════════════════"
  log "STEP 1: CMake Configure"
  log "  Build type   : ${BUILD_TYPE}"
  log "  Build dir    : ${BUILD_DIR}"
  log "  PREFIX_PATH  : ${EXTRA_PREFIX_PATH}"
  log "══════════════════════════════════════════════"

  mkdir -p "${BUILD_DIR}"
  cd "${BUILD_DIR}"

  cmake "${SCRIPT_DIR}" \
    -DCMAKE_BUILD_TYPE="${BUILD_TYPE}" \
    -DBUILD_WITH_NN=OFF \
    -DBUILD_TESTING=OFF \
    -DCMAKE_CXX_STANDARD=17 \
    -DCMAKE_PREFIX_PATH="${EXTRA_PREFIX_PATH}" \
    -DWITH_MPI=OFF \
    -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
    2>&1

  log ""
  log "Configure output summary:"
  log "  ✓ Expected: 'Found OpenCV', 'Found GTSAM', 'Found PCL'"
  log "  ✓ Expected: '[DynOSAM Superbuild] Building WITHOUT dynosam_nn'"
  log "  ✗ Must NOT see: CUDA, TensorRT, ROS"
  cd "${SCRIPT_DIR}"
fi

# ─────────────────────────────────────────────────────────────────────────────
# [STEP 2] CMake Build (target only)
# ─────────────────────────────────────────────────────────────────────────────
if [[ "${CONFIGURE_ONLY}" == "0" ]]; then
  log ""
  log "══════════════════════════════════════════════"
  log "STEP 2: Building targets"
  log "  Targets: dyno_sam  dyno_sam_reconstruction"
  log "  Jobs   : ${JOBS}"
  log "══════════════════════════════════════════════"

  cd "${BUILD_DIR}"

  # Build dyno_sam (original entry point)
  cmake --build . --target dyno_sam -j"${JOBS}" 2>&1 || {
    err "Build of 'dyno_sam' FAILED."
    err "Common causes:"
    err "  - Missing dependencies: run bash setup.sh"
    err "  - conda env not active: conda activate dynosam"
    exit 1
  }

  # Build Phase 2 extraction binary
  cmake --build . --target dyno_sam_reconstruction -j"${JOBS}" 2>&1 || {
    err "Build of 'dyno_sam_reconstruction' FAILED."
    err "Check that nlohmann_json is installed (conda or conda-forge)."
    exit 1
  }

  cd "${SCRIPT_DIR}"

  log ""
  log "══════════════════════════════════════════════"
  log "Build COMPLETE"
  log ""
  log "Executables:"
  find "${BUILD_DIR}" -name "dyno_sam" -o -name "dyno_sam_reconstruction" 2>/dev/null | \
    grep -v CMakeFiles | head -10 | while read -r f; do
      log "  $(file "$f" | head -1)"
    done
  log ""
  log "Run Phase 2 pipeline:"
  log "  python run_pipeline.py \\"
  log "    --dataset_path /path/to/kitti/0004 \\"
  log "    --output_path  outputs"
  log "══════════════════════════════════════════════"
fi
