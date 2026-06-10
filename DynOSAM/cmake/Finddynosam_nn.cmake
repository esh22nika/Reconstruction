# Finddynosam_nn.cmake
# In the superbuild, dynosam_nn is optional (BUILD_WITH_NN=OFF by default).
# When BUILD_WITH_NN=OFF this stub marks it as found-but-empty so the
# generator expression $<$<BOOL:${BUILD_WITH_NN}>:dynosam_nn::dynosam_nn>
# evaluates to nothing.
if(BUILD_WITH_NN AND TARGET dynosam_nn)
  set(dynosam_nn_FOUND TRUE)
  get_target_property(dynosam_nn_INCLUDE_DIRS dynosam_nn INTERFACE_INCLUDE_DIRECTORIES)
else()
  set(dynosam_nn_FOUND FALSE)
  set(dynosam_nn_INCLUDE_DIRS "")
endif()
