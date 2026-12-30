# NoRadar: receive-only (default) or opt-in SoftSIM-gated RX/TX passive bistatic radar on ESP32-S3.
cmake_minimum_required(VERSION 3.22)

option(SDR_ENABLE_TX "Enable opt-in SoftSIM-gated RX/TX variant" OFF)
set(ENV{IDF_COMPONENT_MANAGER} 0)
set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/components")
set(SDKCONFIG_DEFAULTS "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.defaults")
if(SDR_ENABLE_TX)
  list(APPEND SDKCONFIG_DEFAULTS "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.tx")
endif()

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
idf_build_set_property(MINIMAL_BUILD ON)
if(SDR_ENABLE_TX)
  idf_build_set_property(COMPILE_DEFINITIONS "SDR_ENABLE_TX=1" APPEND)
endif()

get_filename_component(repo "${CMAKE_CURRENT_LIST_DIR}" ABSOLUTE)
file(TO_CMAKE_PATH "$ENV{HOME}" home_dir)
file(TO_CMAKE_PATH "$ENV{IDF_PATH}" idf_dir)
foreach(map "${home_dir}=~" "${idf_dir}=/IDF" "${repo}=.")
  if(NOT map MATCHES "^=")
    idf_build_set_property(COMPILE_OPTIONS "-ffile-prefix-map=${map}" APPEND)
  endif()
endforeach()

set(PROJECT_VER "1.3.0")
project(noradar)

if(NOT SDR_ENABLE_TX)
  add_custom_command(TARGET ${CMAKE_PROJECT_NAME}.elf POST_BUILD
    COMMAND ${CMAKE_COMMAND} -DNM=${CMAKE_NM} -DELF=$<TARGET_FILE:${CMAKE_PROJECT_NAME}.elf>
            -P ${CMAKE_CURRENT_LIST_DIR}/no_tx.cmake)
endif()
