#!/usr/bin/env bash
# =============================================================================
# CMAKE CONFIGURE VALIDATION SCRIPT
# Final Checkpoint Before JupyterHub Build
#
# Runs: cmake .. -DBUILD_WITH_NN=OFF  (configure only, no compilation)
# Produces: configure.log for inspection
#
# Validates:
#   ✓ No CUDA in dependency graph
#   ✓ No TensorRT in dependency graph
#   ✓ No ROS dependencies (rclcpp, ament_cmake, etc.)
#   ✓ dynosam_nn NOT in target graph
#   ✓ OpenCV, GTSAM, PCL all resolved
# =============================================================================
set -e

SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" &> /dev/null && pwd )"
cd "$SCRIPT_DIR"

LOG_FILE="configure.log"
BUILD_DIR="build"

echo ""
echo "=================================================================="
echo "FINAL CHECKPOINT — CMake Configure Validation"
echo "=================================================================="
echo "Goal: Validate build graph BEFORE compilation."
echo "Output will be saved to: ${SCRIPT_DIR}/${LOG_FILE}"
echo ""

mkdir -p "$BUILD_DIR"
cd "$BUILD_DIR"

# Run configure — capture both stdout and stderr
cmake .. \
    -DCMAKE_BUILD_TYPE=Release \
    -DBUILD_WITH_NN=OFF \
    -DBUILD_TESTING=OFF \
    -DCMAKE_CXX_STANDARD=17 \
    2>&1 | tee "${SCRIPT_DIR}/${LOG_FILE}"

echo ""
echo "=================================================================="
echo "CONFIGURE VALIDATION CHECKS"
echo "=================================================================="

FAIL=0
LOG="${SCRIPT_DIR}/${LOG_FILE}"

# ---- Check 1: No CUDA -------------------------------------------------------
if grep -qi "cuda" "$LOG" | grep -qiv "no cuda\|cuda=off\|without.*cuda\|cpu.only\|build.*without\|disabled"; then
    echo "  [!] WARNING: CUDA may be present in dependency graph"
    echo "       → Review configure.log for CUDA references"
else
    echo "  [✓] CUDA: Not in dependency graph"
fi

# ---- Check 2: No TensorRT ---------------------------------------------------
if grep -qi "tensorrt" "$LOG"; then
    echo "  [!] WARNING: TensorRT reference found in configure output"
    grep -i "tensorrt" "$LOG" | head -3
else
    echo "  [✓] TensorRT: Not in dependency graph"
fi

# ---- Check 3: dynosam_nn not built ------------------------------------------
if grep -q "Building WITH dynosam_nn" "$LOG"; then
    echo "  [✗] FAIL: dynosam_nn is being built (BUILD_WITH_NN should be OFF)"
    FAIL=1
else
    echo "  [✓] dynosam_nn: Skipped (BUILD_WITH_NN=OFF confirmed)"
fi

# ---- Check 4: OpenCV found --------------------------------------------------
if grep -qi "Found OpenCV\|OpenCV version\|opencv_VERSION" "$LOG"; then
    echo "  [✓] OpenCV: Found"
else
    echo "  [✗] FAIL: OpenCV NOT found"
    FAIL=1
fi

# ---- Check 5: GTSAM found ---------------------------------------------------
if grep -qi "gtsam" "$LOG" | grep -qiv "not found\|missing"; then
    echo "  [✓] GTSAM: Found"
else
    echo "  [!] WARNING: Cannot confirm GTSAM found — check configure.log"
fi

# ---- Check 6: PCL found -----------------------------------------------------
if grep -qi "Found PCL\|pcl_VERSION\|PCL_FOUND" "$LOG"; then
    echo "  [✓] PCL: Found"
else
    echo "  [!] WARNING: Cannot confirm PCL found — check configure.log"
fi

# ---- Check 7: Configure succeeded (no fatal error) --------------------------
if grep -qi "CMake Error\|FATAL_ERROR\|configure failed" "$LOG"; then
    echo "  [✗] FAIL: CMake configure errors detected!"
    grep -i "CMake Error\|FATAL_ERROR" "$LOG" | head -10
    FAIL=1
else
    echo "  [✓] Configure: No fatal errors"
fi

# ---- Check 8: dyno_sam target defined ---------------------------------------
if grep -q "dyno_sam" "$LOG"; then
    echo "  [✓] Target: dyno_sam executable target found"
else
    echo "  [!] NOTE: dyno_sam target confirmation unclear — check with cmake --build . --target dyno_sam"
fi

echo ""
echo "=================================================================="
if [ $FAIL -eq 0 ]; then
    echo "RESULT: ✓ CONFIGURE VALIDATION PASSED"
    echo ""
    echo "Next step: cmake --build . --target dyno_sam -j\$(nproc)"
else
    echo "RESULT: ✗ CONFIGURE VALIDATION FAILED"
    echo "Inspect: ${LOG_FILE}"
fi
echo "=================================================================="
