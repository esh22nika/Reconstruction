#####################################################
# Verify if gtsam was built with the right options

#! _check_gtsam_symbol: identify if a preprocessor define exists in gtsam
#
# Configure a try_compile check and set RESULT to the value of try_compile
# \\arg:result result of try_compile
# \\arg:symbol symbol to check
function(_check_gtsam_symbol result symbol)
    set(GTSAM_CONFIG_FILE "gtsam/config.h")
    set(GTSAM_CONFIG_SYMBOL "${symbol}")
    set(TEST_FILE_LOCATION "${CMAKE_BINARY_DIR}/gtsam_uses_feature_${symbol}.cpp")

    configure_file("${CMAKE_SOURCE_DIR}/cmake/tests/gtsam_uses_feature.cpp.in"
        ${TEST_FILE_LOCATION}
        @ONLY)

    try_compile(TEST_RESULT
        ${CMAKE_BINARY_DIR}
        ${TEST_FILE_LOCATION}
        CMAKE_FLAGS
            "-DINCLUDE_DIRECTORIES=${GTSAM_INCLUDE_DIR}")

    set(${result} ${TEST_RESULT} PARENT_SCOPE)
endfunction()

#! verify_gtsam_config: Warn the user if GTSAM has undesired settings
#
function(verify_gtsam_config)
    _check_gtsam_symbol(GTSAM_ROT3_EXPMAP_FOUND "GTSAM_ROT3_EXPMAP")
    _check_gtsam_symbol(GTSAM_TANGENT_PREINTEGRATION_FOUND "GTSAM_TANGENT_PREINTEGRATION")

    set(GTSAM_SETTINGS_OKAY TRUE)
    if(NOT ${GTSAM_ROT3_EXPMAP_FOUND})
        set(GTSAM_SETTINGS_OKAY FALSE)
        message(WARNING "Detected that the GTSAM version to be used is not configured to use Rot3::Expmap for retractions. You should build GTSAM with GTSAM_ROT3_EXPMAP=ON and GTSAM_USE_QUATERNIONS=OFF.")
    endif()

    if(${GTSAM_TANGENT_PREINTEGRATION_FOUND})
        set(GTSAM_SETTINGS_OKAY FALSE)
        message(WARNING "Detected that the GTSAM version to be used is not configured to use on-manifold IMU preintegration. You should build GTSAM with GTSAM_TANGENT_PREINTEGRATION=OFF.")
    endif()

    if(NOT ${GTSAM_SETTINGS_OKAY})
        message(WARNING "You can disable GTSAM config warnings by setting DYNO_VERIFY_GTSAM_CONFIG=OFF.")
    endif()
endfunction()
