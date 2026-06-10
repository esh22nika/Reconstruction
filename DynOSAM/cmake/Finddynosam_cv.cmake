# Finddynosam_cv.cmake
# In the superbuild, dynosam_cv is built via add_subdirectory().
set(dynosam_cv_FOUND TRUE)
if(TARGET dynosam_cv)
  get_target_property(dynosam_cv_INCLUDE_DIRS dynosam_cv INTERFACE_INCLUDE_DIRECTORIES)
endif()
