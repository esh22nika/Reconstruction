# Finddynosam_opt.cmake
# In the superbuild, dynosam_opt is built via add_subdirectory().
set(dynosam_opt_FOUND TRUE)
if(TARGET dynosam_opt)
  get_target_property(dynosam_opt_INCLUDE_DIRS dynosam_opt INTERFACE_INCLUDE_DIRECTORIES)
endif()
