# LIBXR_SINGLE_CORE 与多配置生成器 LIBXR_DEBUG_BUILD 的缓存及派生回归检查。
# Regression checks for LIBXR_SINGLE_CORE cache handling and multi-config LIBXR_DEBUG_BUILD.
#
# 用法 / Usage:
#   cmake -DWORK=<dir> -DREPO=<repo_root> -P test/automatic/cmake/config_options.cmake

cmake_minimum_required(VERSION 3.19)
if(NOT DEFINED WORK OR "${WORK}" STREQUAL "")
  message(FATAL_ERROR "WORK must be set to a dedicated scratch directory.")
endif()
if(NOT DEFINED REPO OR "${REPO}" STREQUAL "")
  set(REPO "${CMAKE_CURRENT_LIST_DIR}/../../..")
endif()
get_filename_component(WORK "${WORK}" ABSOLUTE)
get_filename_component(REPO "${REPO}" ABSOLUTE)
include("${CMAKE_CURRENT_LIST_DIR}/work_dir_guard.cmake")
xr_prepare_cmake_test_work_dir("${WORK}" "${REPO}" WORK)

set(_consumer "${WORK}/consumer")
file(MAKE_DIRECTORY "${_consumer}")
file(
  WRITE "${_consumer}/probe.cpp"
  "#ifdef EXPECT_DEBUG_DEFINED\n"
  "#if !defined(LIBXR_DEBUG_BUILD)\n"
  "#error expected LIBXR_DEBUG_BUILD defined\n"
  "#endif\n"
  "#endif\n"
  "#ifdef EXPECT_DEBUG_UNDEFINED\n"
  "#if defined(LIBXR_DEBUG_BUILD)\n"
  "#error expected LIBXR_DEBUG_BUILD undefined\n"
  "#endif\n"
  "#endif\n"
  "#if !defined(LIBXR_SINGLE_CORE)\n"
  "#error expected LIBXR_SINGLE_CORE defined\n"
  "#endif\n"
  "int main() { return 0; }\n"
)
file(
  WRITE "${_consumer}/CMakeLists.txt"
  "cmake_minimum_required(VERSION 3.19)
project(config_probe LANGUAGES C CXX ASM)
set(LIBXR_TEST_BUILD OFF CACHE BOOL \"\" FORCE)
add_subdirectory(\"${REPO}\" libxr_sub)
add_library(probe OBJECT probe.cpp)
option(PROBE_EXPECT_DEBUG_IN_RELEASE \"\" OFF)
if(PROBE_EXPECT_DEBUG_IN_RELEASE)
  target_compile_definitions(probe PRIVATE
    \$<TARGET_PROPERTY:xr,INTERFACE_COMPILE_DEFINITIONS>
    EXPECT_DEBUG_DEFINED
  )
else()
  target_compile_definitions(probe PRIVATE
    \$<TARGET_PROPERTY:xr,INTERFACE_COMPILE_DEFINITIONS>
    \$<\$<CONFIG:Debug>:EXPECT_DEBUG_DEFINED>
    \$<\$<CONFIG:Release>:EXPECT_DEBUG_UNDEFINED>
  )
endif()
function(_dump_defs)
  get_target_property(_defs xr INTERFACE_COMPILE_DEFINITIONS)
  file(WRITE \"\${CMAKE_BINARY_DIR}/xr_defs.txt\" \"\${_defs}\")
endfunction()
cmake_language(DEFER CALL _dump_defs)
"
)

find_program(_ninja_exe NAMES ninja ninja-build)
set(_parent_gen "${TEST_GENERATOR}")
if("${_parent_gen}" STREQUAL "" AND DEFINED ENV{CMAKE_GENERATOR})
  set(_parent_gen "$ENV{CMAKE_GENERATOR}")
endif()
set(_parent_make "")
if(DEFINED TEST_MAKE_PROGRAM AND NOT "${TEST_MAKE_PROGRAM}" STREQUAL "")
  set(_parent_make "${TEST_MAKE_PROGRAM}")
  if("${_parent_gen}" MATCHES "Ninja")
    set(_ninja_exe "${_parent_make}")
  endif()
endif()
set(_single_gen_args "")
if(NOT "${_parent_gen}" STREQUAL "")
  if("${_parent_gen}" MATCHES "Multi-Config|Visual Studio|Xcode")
    if(_ninja_exe)
      set(_single_gen_args -G Ninja "-DCMAKE_MAKE_PROGRAM=${_ninja_exe}")
    else()
      set(_single_gen_args -G "Unix Makefiles")
    endif()
  else()
    set(_single_gen_args -G "${_parent_gen}")
    if(NOT "${_parent_make}" STREQUAL "")
      list(APPEND _single_gen_args "-DCMAKE_MAKE_PROGRAM=${_parent_make}")
    endif()
  endif()
endif()

function(_run_cfg label bin multi_config out_defs)
  if(multi_config)
    set(_mc_types "-DCMAKE_CONFIGURATION_TYPES=Debug;Release")
    execute_process(
      COMMAND
        "${CMAKE_COMMAND}" -S "${_consumer}" -B "${bin}" -G "Ninja Multi-Config"
        "-DCMAKE_MAKE_PROGRAM=${_ninja_exe}" "${_mc_types}" ${ARGN}
      RESULT_VARIABLE _rc
      OUTPUT_VARIABLE _out
      ERROR_VARIABLE _err
    )
  else()
    execute_process(
      COMMAND "${CMAKE_COMMAND}" -S "${_consumer}" -B "${bin}" ${_single_gen_args} ${ARGN}
      RESULT_VARIABLE _rc
      OUTPUT_VARIABLE _out
      ERROR_VARIABLE _err
    )
  endif()
  if(NOT _rc EQUAL 0)
    message(FATAL_ERROR "${label} configure failed:\n${_out}\n${_err}")
  endif()
  file(READ "${bin}/xr_defs.txt" _defs)
  set(${out_defs} "${_defs}" PARENT_SCOPE)
endfunction()

function(_run_build label bin cfg)
  execute_process(
    COMMAND "${CMAKE_COMMAND}" --build "${bin}" --config "${cfg}" --target probe -j 4
    RESULT_VARIABLE _rc
    OUTPUT_VARIABLE _out
    ERROR_VARIABLE _err
  )
  if(NOT _rc EQUAL 0)
    message(FATAL_ERROR "${label} (${cfg}) build failed:\n${_out}\n${_err}")
  endif()
endfunction()

# Case 1: 同一构建目录先 none 再切换 linux，LIBXR_SINGLE_CORE 必须重算为 0。
set(_b1 "${WORK}/b_switch_single_core")
_run_cfg(case1a "${_b1}" OFF _defs1a -DLIBXR_SYSTEM=none -DLIBXR_DRIVER=linux)
if(NOT _defs1a MATCHES "LIBXR_SINGLE_CORE=\\$<BOOL:ON>")
  message(FATAL_ERROR "case1a: expected LIBXR_SINGLE_CORE ON for none, got: ${_defs1a}")
endif()
_run_cfg(case1b "${_b1}" OFF _defs1b -DLIBXR_SYSTEM=linux -DLIBXR_DRIVER=linux)
if(NOT _defs1b MATCHES "LIBXR_SINGLE_CORE=\\$<BOOL:OFF>")
  message(FATAL_ERROR "case1b: stale LIBXR_SINGLE_CORE after none->linux: ${_defs1b}")
endif()

# Case 2: 显式传入 -DLIBXR_SINGLE_CORE=ON 时应保持缓存并继续生效。
set(_b2 "${WORK}/b_explicit_single_core")
_run_cfg(
  case2a "${_b2}" OFF _defs2a -DLIBXR_SYSTEM=none -DLIBXR_DRIVER=linux -DLIBXR_SINGLE_CORE=ON
)
_run_cfg(case2b "${_b2}" OFF _defs2b -DLIBXR_SYSTEM=linux -DLIBXR_DRIVER=linux)
if(NOT _defs2b MATCHES "LIBXR_SINGLE_CORE=\\$<BOOL:ON>")
  message(FATAL_ERROR "case2b: explicit LIBXR_SINGLE_CORE=ON lost on reconfigure: ${_defs2b}")
endif()

# Case 3: 单配置生成器 Debug <-> Release 重配，LIBXR_DEBUG_BUILD 必须同步切换。
set(_b3 "${WORK}/b_single_debug")
_run_cfg(
  case3a "${_b3}" OFF _defs3a -DLIBXR_SYSTEM=linux -DLIBXR_DRIVER=linux -DCMAKE_BUILD_TYPE=Debug
)
if(NOT _defs3a MATCHES "(^|;)LIBXR_DEBUG_BUILD(;|$)")
  message(FATAL_ERROR "case3a: expected LIBXR_DEBUG_BUILD on Debug: ${_defs3a}")
endif()
_run_cfg(
  case3b "${_b3}" OFF _defs3b -DLIBXR_SYSTEM=linux -DLIBXR_DRIVER=linux -DCMAKE_BUILD_TYPE=Release
)
if(_defs3b MATCHES "LIBXR_DEBUG_BUILD")
  message(FATAL_ERROR "case3b: unexpected LIBXR_DEBUG_BUILD after Debug->Release: ${_defs3b}")
endif()

# Case 4-6: Ninja Multi-Config 默认 $<CONFIG:Debug> 及显式 OFF/ON 覆盖与单文件编译验证。
if(NOT _ninja_exe)
  message(STATUS "Skipping Ninja Multi-Config checks: ninja executable not found")
else()
  set(_b4 "${WORK}/b_multi_config")
  _run_cfg(case4 "${_b4}" ON _defs4 -DLIBXR_SYSTEM=linux -DLIBXR_DRIVER=linux)
  if(NOT _defs4 MATCHES "\\$<\\$<CONFIG:Debug>:LIBXR_DEBUG_BUILD>")
    message(FATAL_ERROR "case4: expected multi-config genex in xr_defs: ${_defs4}")
  endif()
  _run_build(case4 "${_b4}" Debug)
  _run_build(case4 "${_b4}" Release)

  set(_b5 "${WORK}/b_multi_explicit_off")
  _run_cfg(case5 "${_b5}" ON _defs5 -DLIBXR_SYSTEM=linux -DLIBXR_DRIVER=linux -DLIBXR_DEBUG_BUILD=OFF)
  if(_defs5 MATCHES "LIBXR_DEBUG_BUILD")
    message(FATAL_ERROR "case5: explicit LIBXR_DEBUG_BUILD=OFF ignored in multi-config: ${_defs5}")
  endif()

  set(_b6 "${WORK}/b_multi_explicit_on")
  _run_cfg(
    case6 "${_b6}" ON _defs6 -DLIBXR_SYSTEM=linux -DLIBXR_DRIVER=linux -DLIBXR_DEBUG_BUILD=ON
    -DPROBE_EXPECT_DEBUG_IN_RELEASE=ON
  )
  if(NOT _defs6 MATCHES "(^|;)LIBXR_DEBUG_BUILD(;|$)")
    message(FATAL_ERROR "case6: explicit LIBXR_DEBUG_BUILD=ON ignored in multi-config: ${_defs6}")
  endif()
  _run_build(case6 "${_b6}" Release)
endif()
