# Finddynosam_common.cmake
# In the superbuild, dynosam_common is built via add_subdirectory() and its
# targets (dynosam_common::dynosam_common) are available globally.
# This stub satisfies the find_package() call in child packages.
set(dynosam_common_FOUND TRUE)
# Include dirs are set by the target itself via target_include_directories(PUBLIC)
# Child packages must use target-based linking: dynosam_common::dynosam_common
if(TARGET dynosam_common)
  get_target_property(dynosam_common_INCLUDE_DIRS dynosam_common INTERFACE_INCLUDE_DIRECTORIES)
endif()
