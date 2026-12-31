# Build the fixed-IP extension privately. Leave the SDK checkout and system ROS
# installation untouched. Packaged builds can use a patched shared SDK instead.
set(LIVOX_SDK2_SOURCE_DIR "${PROJECT_SOURCE_DIR}/../Livox-SDK2" CACHE PATH
    "Livox-SDK2 1.5.2 source tree (empty to use an installed SDK)")
if(EXISTS "${LIVOX_SDK2_SOURCE_DIR}/sdk_core/CMakeLists.txt")
  set(sdk_copy "${CMAKE_CURRENT_BINARY_DIR}/livox_sdk2_src")
  set(sdk_patch "${PROJECT_SOURCE_DIR}/patches/livox-sdk2-fixed-ip.patch")
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${sdk_patch}")
  file(COPY "${LIVOX_SDK2_SOURCE_DIR}/include" "${LIVOX_SDK2_SOURCE_DIR}/sdk_core"
            "${LIVOX_SDK2_SOURCE_DIR}/3rdparty" DESTINATION "${sdk_copy}")
  execute_process(COMMAND ${CMAKE_COMMAND} -E env "GIT_CEILING_DIRECTORIES=${CMAKE_CURRENT_BINARY_DIR}"
                          git apply --whitespace=nowarn "${sdk_patch}"
                  WORKING_DIRECTORY "${sdk_copy}" RESULT_VARIABLE patch_status)
  if(NOT patch_status EQUAL 0)
    message(FATAL_ERROR "Cannot apply fixed-IP patch. Use Livox-SDK2 c0796f0.")
  endif()
  add_subdirectory("${sdk_copy}/sdk_core" livox_sdk2_build EXCLUDE_FROM_ALL)
  set_target_properties(livox_lidar_sdk_static PROPERTIES POSITION_INDEPENDENT_CODE ON)
  target_compile_options(livox_lidar_sdk_static PRIVATE -include cstdint -w)
  # SDK2 vendors its own spdlog. Keep it separate from ROS's system spdlog.
  if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    target_link_options(livox_lidar_sdk_static INTERFACE
                        "LINKER:--exclude-libs,liblivox_lidar_sdk_static.a")
  endif()
  set(LIVOX_LIDAR_SDK_LIBRARY livox_lidar_sdk_static)
  set(LIVOX_LIDAR_SDK_INCLUDE_DIR "${sdk_copy}/include")
else()
  find_library(LIVOX_LIDAR_SDK_LIBRARY liblivox_lidar_sdk_shared.so /usr/local/lib REQUIRED)
  find_path(LIVOX_LIDAR_SDK_INCLUDE_DIR NAMES livox_lidar_api.h REQUIRED)
endif()
