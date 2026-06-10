cmake_minimum_required(VERSION 3.17)

project(dynosam_superbuild LANGUAGES C CXX)

# =============================================================================
# SUPERBUILD — DynOSAM without ROS / CUDA / TensorRT
#
# Usage:
#   mkdir -p build && cd build
#   cmake .. -DBUILD_WITH_NN=OFF -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
#   cmake --build . --target dyno_sam -j$(nproc)
#
# Hard requirements:
#   - No CUDA
#   - No TensorRT
#   - No ROS dependencies
# =============================================================================

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# ---- Options ----------------------------------------------------------------
option(BUILD_WITH_NN    "Build dynosam_nn (requires CUDA, TensorRT, pybind11)" OFF)
option(BUILD_TESTING    "Build unit tests" OFF)

if(BUILD_WITH_NN)
  message(STATUS "[DynOSAM Superbuild] Building WITH dynosam_nn (CUDA/TensorRT required)")
else()
  message(STATUS "[DynOSAM Superbuild] Building WITHOUT dynosam_nn (CPU-only mode)")
endif()

if(BUILD_WITH_NN)
  enable_language(CUDA)
endif()

# ---- Inject AmentStubs so each sub-package CMakeLists resolves ament macros --
# This directory contains: AmentStubs.cmake, Findament_cmake.cmake, etc.
list(INSERT CMAKE_MODULE_PATH 0 "${CMAKE_SOURCE_DIR}/cmake")

# Also include dynosam/cmake which has FindGflags.cmake, FindGlog.cmake,
# VerifyGtsamConfig.cmake (used by dynosam_common and dynosam sub-packages).
# Sub-packages use: list(INSERT CMAKE_MODULE_PATH 0 ${CMAKE_SOURCE_DIR}/cmake)
# In the superbuild context CMAKE_SOURCE_DIR = DynOSAM/ root.
# We copy VerifyGtsamConfig there; Gflags/Glog come from dynosam/cmake.
list(APPEND CMAKE_MODULE_PATH "${CMAKE_SOURCE_DIR}/dynosam/cmake")

# ---- Real system dependencies -----------------------------------------------
# These are shared across all sub-packages and found once here.

set(WITH_MPI OFF CACHE BOOL "Disable MPI in PCL" FORCE)

find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(GTSAM REQUIRED)
find_package(Boost REQUIRED)
find_package(TBB REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters features)

# glog / gflags — custom finders in dynosam/cmake/ (already in CMAKE_MODULE_PATH above)
find_package(Gflags REQUIRED)
find_package(Glog REQUIRED)

# nlohmann_json — any 3.x is acceptable (conda-forge version varies)
find_package(nlohmann_json 3.2.0 REQUIRED)

# config_utilities (MIT-SPARK)
find_package(config_utilities REQUIRED)

# opengv
find_package(opengv REQUIRED)

# png++ (libpng-dev)
find_package(PNG REQUIRED)

# ---- Ensure Boost::boost target exists (older CMake compat) -----------------
if(NOT TARGET Boost::boost)
  add_library(Boost::boost INTERFACE IMPORTED)
  set_target_properties(Boost::boost PROPERTIES
    INTERFACE_LINK_LIBRARIES    "${Boost_LIBRARIES}"
    INTERFACE_INCLUDE_DIRECTORIES "${Boost_INCLUDE_DIRS}")
endif()

# ---- Package config output dir (so sub-packages find each other) ------------
# We export each package's config into a shared prefix so find_package() works
# for inter-package deps.
set(CMAKE_PREFIX_PATH "${CMAKE_BINARY_DIR}/exports" ${CMAKE_PREFIX_PATH})

# ---- Build sub-packages in dependency order ---------------------------------
# Each add_subdirectory() builds the package as part of this unified project.
# ament macros are no-ops (via AmentStubs), so they won't break the build.

add_subdirectory(dynosam_common)
add_subdirectory(dynosam_cv)
add_subdirectory(dynosam_opt)

if(BUILD_WITH_NN)
  add_subdirectory(dynosam_nn)
endif()

add_subdirectory(dynosam)

# ---- Summary ----------------------------------------------------------------
message(STATUS "")
message(STATUS "===== DynOSAM Superbuild Configuration Summary =====")
message(STATUS "  Build type        : ${CMAKE_BUILD_TYPE}")
message(STATUS "  C++ standard      : ${CMAKE_CXX_STANDARD}")
message(STATUS "  Build with NN     : ${BUILD_WITH_NN}")
message(STATUS "  Build testing     : ${BUILD_TESTING}")
message(STATUS "  OpenCV version    : ${OpenCV_VERSION}")
message(STATUS "  GTSAM found       : ${GTSAM_FOUND}")
message(STATUS "  PCL version       : ${PCL_VERSION}")
message(STATUS "  Eigen3 version    : ${EIGEN3_VERSION}")
message(STATUS "  Targets to build  : dyno_sam")
message(STATUS "====================================================")
message(STATUS "")
