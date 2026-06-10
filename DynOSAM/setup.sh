#!/usr/bin/env bash
# =============================================================================
# setup.sh  —  DynOSAM/DynORecon Portable Setup (NO SUDO, Conda-based)
# =============================================================================
# Installs ALL dependencies needed for Phase 2 pipeline on JupyterHub or any
# Linux environment with Conda available but WITHOUT sudo access.
#
# Strategy:
#   • All C++ deps (OpenCV, GTSAM, PCL, Eigen, Boost, TBB, etc.) via conda-forge
#   • Source-built: opengv, config_utilities (small, no conda package)
#   • Python deps via conda + pip
#   • Open3D via pip (no conda package for GPU build)
#
# Usage:
#   bash setup.sh [--env-name dynosam] [--prefix /custom/prefix]
#                 [--skip-source-builds] [--python-only]
#
# After this script completes:
#   conda activate dynosam
#   bash build.sh
# =============================================================================
set -euo pipefail
IFS=$'\n\t'

# ─────────────────────────────────────────────────────────────────────────────
# Defaults
# ─────────────────────────────────────────────────────────────────────────────
ENV_NAME="dynosam"
PYTHON_VERSION="3.10"
SKIP_SOURCE_BUILDS=0
PYTHON_ONLY=0
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# Parse arguments
while [[ $# -gt 0 ]]; do
  case "$1" in
    --env-name)       ENV_NAME="$2";   shift 2 ;;
    --python-version) PYTHON_VERSION="$2"; shift 2 ;;
    --skip-source-builds) SKIP_SOURCE_BUILDS=1; shift ;;
    --python-only)    PYTHON_ONLY=1;   shift ;;
    *) echo "Unknown arg: $1"; exit 1 ;;
  esac
done

# ─────────────────────────────────────────────────────────────────────────────
# Utilities
# ─────────────────────────────────────────────────────────────────────────────
log()  { echo -e "\033[1;36m[setup]\033[0m $*"; }
ok()   { echo -e "\033[1;32m[  OK ]\033[0m $*"; }
warn() { echo -e "\033[1;33m[ WARN]\033[0m $*"; }
err()  { echo -e "\033[1;31m[ERROR]\033[0m $*" >&2; }

# ─────────────────────────────────────────────────────────────────────────────
# Verify conda is available
# ─────────────────────────────────────────────────────────────────────────────
if ! command -v conda &>/dev/null; then
  err "conda not found. Please install Miniconda/Anaconda first."
  err "  wget https://repo.anaconda.com/miniconda/Miniconda3-latest-Linux-x86_64.sh"
  err "  bash Miniconda3-latest-Linux-x86_64.sh -b -p \$HOME/miniconda3"
  err "  source \$HOME/miniconda3/etc/profile.d/conda.sh"
  exit 1
fi
CONDA_BASE=$(conda info --base)
source "${CONDA_BASE}/etc/profile.d/conda.sh"
ok "Conda found: $(conda --version)  base=${CONDA_BASE}"

# ─────────────────────────────────────────────────────────────────────────────
# [0] Create / check conda environment
# ─────────────────────────────────────────────────────────────────────────────
log ""
log "[0/5] Setting up conda environment: ${ENV_NAME}"
if conda env list | grep -qE "^${ENV_NAME}\s"; then
  warn "Environment '${ENV_NAME}' already exists. Reusing it."
else
  conda create -n "${ENV_NAME}" python="${PYTHON_VERSION}" -y
  ok "Created conda env: ${ENV_NAME}"
fi
conda activate "${ENV_NAME}"
ok "Activated: ${ENV_NAME}  (Python $(python --version))"

PREFIX="$(conda info --json | python -c "import sys,json; d=json.load(sys.stdin); print([e for e in d['envs'] if '${ENV_NAME}' in e][0])")"
log "  Conda prefix: ${PREFIX}"

if [[ "${PYTHON_ONLY}" == "1" ]]; then
  log "  --python-only: skipping C++ deps, jumping to Python packages."
fi

# ─────────────────────────────────────────────────────────────────────────────
# [1] C++ build toolchain and core deps via conda-forge
# ─────────────────────────────────────────────────────────────────────────────
if [[ "${PYTHON_ONLY:-0}" == "0" ]]; then
  log ""
  log "[1/5] Installing C++ dependencies via conda-forge..."
  conda install -n "${ENV_NAME}" -c conda-forge -y \
    cmake ninja pkg-config git wget \
    cxx-compiler c-compiler \
    eigen \
    boost-cpp \
    tbb-devel \
    opencv \
    pcl \
    gflags \
    glog \
    libpng \
    pngpp \
    nlohmann_json \
    suitesparse \
    || { err "conda install of C++ deps failed"; exit 1; }
  ok "C++ base deps installed."

  # ─── GTSAM 4.2 ────────────────────────────────────────────────────────────
  log ""
  log "[2/5] Installing/building GTSAM 4.2..."
  # Try conda-forge first (may have it)
  if conda install -n "${ENV_NAME}" -c conda-forge -y gtsam 2>/dev/null; then
    GTSAM_VER=$(conda list -n "${ENV_NAME}" | awk '/^gtsam/ {print $2}')
    ok "GTSAM installed via conda: ${GTSAM_VER}"
  else
    warn "GTSAM not in conda-forge, building from source..."
    GTSAM_BUILD_DIR="${PREFIX}/src/gtsam_build"
    mkdir -p "${GTSAM_BUILD_DIR}" && cd "${GTSAM_BUILD_DIR}"
    if [ ! -d "gtsam" ]; then
      git clone --branch 4.2.0 --depth 1 https://github.com/borglab/gtsam.git
    fi
    cd gtsam && mkdir -p build && cd build
    cmake .. \
      -DCMAKE_INSTALL_PREFIX="${PREFIX}" \
      -DCMAKE_BUILD_TYPE=Release \
      -DGTSAM_USE_SYSTEM_EIGEN=ON \
      -DGTSAM_BUILD_TESTS=OFF \
      -DGTSAM_BUILD_EXAMPLES_ALWAYS=OFF \
      -DGTSAM_BUILD_UNSTABLE=ON \
      -DGTSAM_POSE3_EXPMAP=ON \
      -DGTSAM_ROT3_EXPMAP=ON \
      -DGTSAM_TANGENT_PREINTEGRATION=OFF \
      -GNinja
    ninja -j"$(nproc)"
    ninja install
    cd "${SCRIPT_DIR}"
    ok "GTSAM 4.2.0 installed to ${PREFIX}"
  fi
fi

# ─────────────────────────────────────────────────────────────────────────────
# [3/5] Source-built deps: opengv, config_utilities
# ─────────────────────────────────────────────────────────────────────────────
if [[ "${PYTHON_ONLY:-0}" == "0" && "${SKIP_SOURCE_BUILDS}" == "0" ]]; then
  log ""
  log "[3/5] Building source-only deps: opengv, config_utilities..."

  SRC_DIR="${PREFIX}/src"
  mkdir -p "${SRC_DIR}"

  # opengv
  if [ ! -f "${PREFIX}/lib/libopengv.a" ] && [ ! -f "${PREFIX}/lib64/libopengv.a" ]; then
    log "  Building opengv..."
    mkdir -p "${SRC_DIR}/opengv_build" && cd "${SRC_DIR}/opengv_build"
    if [ ! -d "opengv" ]; then
      git clone --depth 1 https://github.com/laurentkneip/opengv.git
    fi
    cd opengv && mkdir -p build && cd build
    cmake .. \
      -DCMAKE_INSTALL_PREFIX="${PREFIX}" \
      -DCMAKE_BUILD_TYPE=Release \
      -DBUILD_TESTS=OFF \
      -GNinja
    ninja -j"$(nproc)"
    ninja install
    cd "${SCRIPT_DIR}"
    ok "  opengv installed."
  else
    ok "  opengv already installed."
  fi

  # config_utilities
  if [ ! -f "${PREFIX}/include/config_utilities/config_utilities.h" ]; then
    log "  Building config_utilities..."
    mkdir -p "${SRC_DIR}/config_utils" && cd "${SRC_DIR}/config_utils"
    if [ ! -d "config_utilities" ]; then
      git clone https://github.com/MIT-SPARK/config_utilities.git
    fi
    cd config_utilities/config_utilities && mkdir -p build && cd build
    cmake .. \
      -DCMAKE_INSTALL_PREFIX="${PREFIX}" \
      -DCMAKE_BUILD_TYPE=Release \
      -GNinja
    ninja -j"$(nproc)"
    ninja install
    cd "${SCRIPT_DIR}"
    ok "  config_utilities installed."
  else
    ok "  config_utilities already installed."
  fi
fi

# ─────────────────────────────────────────────────────────────────────────────
# [4/5] Python packages
# ─────────────────────────────────────────────────────────────────────────────
log ""
log "[4/5] Installing Python packages..."

conda install -n "${ENV_NAME}" -c conda-forge -y \
  numpy \
  scipy \
  matplotlib \
  pyyaml \
  tqdm \
  ipykernel \
  jupyterlab \
  || true

# pip-only packages
pip install --upgrade pip --quiet
pip install \
  open3d \
  opencv-python-headless \
  || { warn "Some pip packages failed to install (may already be present)"; }

ok "Python packages installed."

# ─────────────────────────────────────────────────────────────────────────────
# [5/5] Environment verification
# ─────────────────────────────────────────────────────────────────────────────
log ""
log "[5/5] Verifying environment..."

python - <<'EOF'
import importlib, sys
required = ["numpy", "cv2", "matplotlib", "yaml", "open3d"]
missing  = []
for m in required:
    try:
        importlib.import_module(m)
        print(f"  [OK] {m}")
    except ImportError:
        print(f"  [!!] MISSING: {m}")
        missing.append(m)
if missing:
    print(f"\nMissing packages: {missing}", file=sys.stderr)
    sys.exit(1)
EOF

echo ""
echo "============================================================"
echo "  DynOSAM Setup COMPLETE"
echo ""
echo "  Active conda env : ${ENV_NAME}"
echo "  Conda prefix     : ${PREFIX}"
echo ""
echo "  Next steps:"
echo "    conda activate ${ENV_NAME}"
echo "    bash build.sh"
echo "    python run_pipeline.py --dataset_path <kitti/XXXX> \\"
echo "                           --output_path outputs"
echo "============================================================"
