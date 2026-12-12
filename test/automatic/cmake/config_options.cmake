# LIBXR_SINGLE_CORE 与多配置生成器 LIBXR_DEBUG_BUILD 的缓存及派生回归检查。
# Regression checks for LIBXR_SINGLE_CORE cache handling and multi-config LIBXR_DEBUG_BUILD.
#
# 用法 / Usage:
#   cmake -DWORK=<dir> -DREPO=<repo_root> -P test/automatic/cmake/config_options.cmake

cmake_minimum_required(VERSION 3.19)
if(NOT DEFINED WORK OR "${WORK}" STREQUAL "")
  message(FATAL_ERROR "WORK must be set to a dedicated scratch directory.")
endif()
file(REAL_PATH "${CMAKE_CURRENT_LIST_DIR}/../../.." _repo_real)
get_filename_component(_work_cur "${WORK}" ABSOLUTE)
set(_work_tail "")
while(NOT EXISTS "${_work_cur}")
  get_filename_component(_work_leaf "${_work_cur}" NAME)
  get_filename_component(_work_parent "${_work_cur}" DIRECTORY)
  if("${_work_parent}" STREQUAL "" OR "${_work_parent}" STREQUAL "${_work_cur}")
    break()
  endif()
  if("${_work_tail}" STREQUAL "")
    set(_work_tail "${_work_leaf}")
  else()
    set(_work_tail "${_work_leaf}/${_work_tail}")
  endif()
  set(_work_cur "${_work_parent}")
endwhile()
if(EXISTS "${_work_cur}")
  file(REAL_PATH "${_work_cur}" _work_cur)
endif()
if(NOT "${_work_tail}" STREQUAL "")
  string(REGEX REPLACE "/+$" "" _work_cur "${_work_cur}")
  set(_work_abs "${_work_cur}/${_work_tail}")
else()
  set(_work_abs "${_work_cur}")
endif()
file(TO_CMAKE_PATH "${_work_abs}" _work_cmp)
file(TO_CMAKE_PATH "${_repo_real}" _repo_cmp)
if(CMAKE_HOST_WIN32 OR APPLE)
  string(TOLOWER "${_work_cmp}" _work_cmp)
  string(TOLOWER "${_repo_cmp}" _repo_cmp)
endif()
string(REGEX REPLACE "/+$" "" _work_cmp "${_work_cmp}")
string(REGEX REPLACE "/+$" "" _repo_cmp "${_repo_cmp}")
string(FIND "${_repo_cmp}/" "${_work_cmp}/" _work_is_repo_prefix)
string(FIND "${_work_cmp}/" "${_repo_cmp}/" _repo_is_work_prefix)
set(_in_repo_build_tree FALSE)
if(_repo_is_work_prefix EQUAL 0 AND NOT "${_work_cmp}" STREQUAL "${_repo_cmp}")
  get_filename_component(_probe_dir "${_work_abs}" DIRECTORY)
  while(NOT "${_probe_dir}" STREQUAL "")
    file(TO_CMAKE_PATH "${_probe_dir}" _probe_cmp)
    if(CMAKE_HOST_WIN32 OR APPLE)
      string(TOLOWER "${_probe_cmp}" _probe_cmp)
    endif()
    string(REGEX REPLACE "/+$" "" _probe_cmp "${_probe_cmp}")
    if("${_probe_cmp}" STREQUAL "${_repo_cmp}")
      break()
    endif()
    if(EXISTS "${_probe_dir}/CMakeCache.txt")
      set(_in_repo_build_tree TRUE)
      break()
    endif()
    get_filename_component(_next_probe "${_probe_dir}" DIRECTORY)
    if("${_next_probe}" STREQUAL "${_probe_dir}")
      break()
    endif()
    set(_probe_dir "${_next_probe}")
  endwhile()
endif()
if("${_work_cmp}" STREQUAL ""
   OR _work_cmp MATCHES "^([A-Za-z]:)?$"
   OR EXISTS "${_work_abs}/CMakeCache.txt"
   OR EXISTS "${_work_abs}/.git"
   OR _work_is_repo_prefix EQUAL 0
   OR (_repo_is_work_prefix EQUAL 0 AND NOT _in_repo_build_tree)
)
  message(FATAL_ERROR "Refusing unsafe WORK path: ${_work_abs}")
endif()
file(REMOVE_RECURSE "${_work_abs}")
file(MAKE_DIRECTORY "${_work_abs}")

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
set(_single_gen_args "")
if(NOT "${_parent_gen}" STREQUAL "")
  if("${_parent_gen}" MATCHES "Multi-Config|Visual Studio|Xcode")
    if(_ninja_exe)
      set(_single_gen_args -G Ninja)
    else()
      set(_single_gen_args -G "Unix Makefiles")
    endif()
  else()
    set(_single_gen_args -G "${_parent_gen}")
  endif()
endif()

# ----------------------------------------------------------------------------
# Case 1: 同一构建目录先 none 再切换 linux，LIBXR_SINGLE_CORE 必须重算为 0。
# ----------------------------------------------------------------------------
set(_b1 "${WORK}/b_switch_single_core")
execute_process(
  COMMAND "${CMAKE_COMMAND}" -S "${_consumer}" -B "${_b1}" ${_single_gen_args}
          -DLIBXR_SYSTEM=none -DLIBXR_DRIVER=linux
  RESULT_VARIABLE _rc1a
  OUTPUT_VARIABLE _out1a
  ERROR_VARIABLE _err1a
)
if(NOT _rc1a EQUAL 0)
  message(FATAL_ERROR "case1a configure none failed:\n${_out1a}\n${_err1a}")
endif()
file(READ "${_b1}/xr_defs.txt" _defs1a)
if(NOT _defs1a MATCHES "LIBXR_SINGLE_CORE=\\$<BOOL:ON>")
  message(FATAL_ERROR "case1a: expected LIBXR_SINGLE_CORE ON for none, got: ${_defs1a}")
endif()

execute_process(
  COMMAND "${CMAKE_COMMAND}" -S "${_consumer}" -B "${_b1}" ${_single_gen_args}
          -DLIBXR_SYSTEM=linux -DLIBXR_DRIVER=linux
  RESULT_VARIABLE _rc1b
  OUTPUT_VARIABLE _out1b
  ERROR_VARIABLE _err1b
)
if(NOT _rc1b EQUAL 0)
  message(FATAL_ERROR "case1b reconfigure linux failed:\n${_out1b}\n${_err1b}")
endif()
file(READ "${_b1}/xr_defs.txt" _defs1b)
if(NOT _defs1b MATCHES "LIBXR_SINGLE_CORE=\\$<BOOL:OFF>")
  message(
    FATAL_ERROR "case1b: stale LIBXR_SINGLE_CORE leaked after none->linux: ${_defs1b}"
  )
endif()

# ----------------------------------------------------------------------------
# Case 2: 显式传入 -DLIBXR_SINGLE_CORE=ON 时应保持缓存并继续生效。
# ----------------------------------------------------------------------------
set(_b2 "${WORK}/b_explicit_single_core")
execute_process(
  COMMAND "${CMAKE_COMMAND}" -S "${_consumer}" -B "${_b2}" ${_single_gen_args}
          -DLIBXR_SYSTEM=none -DLIBXR_DRIVER=linux -DLIBXR_SINGLE_CORE=ON
  RESULT_VARIABLE _rc2a
  OUTPUT_QUIET ERROR_QUIET
)
if(NOT _rc2a EQUAL 0)
  message(FATAL_ERROR "case2a explicit configure failed")
endif()
execute_process(
  COMMAND "${CMAKE_COMMAND}" -S "${_consumer}" -B "${_b2}" ${_single_gen_args}
          -DLIBXR_SYSTEM=linux -DLIBXR_DRIVER=linux
  RESULT_VARIABLE _rc2b
  OUTPUT_QUIET ERROR_QUIET
)
if(NOT _rc2b EQUAL 0)
  message(FATAL_ERROR "case2b explicit reconfigure failed")
endif()
file(READ "${_b2}/xr_defs.txt" _defs2b)
if(NOT _defs2b MATCHES "LIBXR_SINGLE_CORE=\\$<BOOL:ON>")
  message(
    FATAL_ERROR "case2b: explicit LIBXR_SINGLE_CORE=ON lost on reconfigure: ${_defs2b}"
  )
endif()

# ----------------------------------------------------------------------------
# Case 3: 单配置生成器 Debug <-> Release 重配，LIBXR_DEBUG_BUILD 必须同步切换。
# ----------------------------------------------------------------------------
set(_b3 "${WORK}/b_single_debug")
execute_process(
  COMMAND "${CMAKE_COMMAND}" -S "${_consumer}" -B "${_b3}" ${_single_gen_args}
          -DLIBXR_SYSTEM=linux -DLIBXR_DRIVER=linux -DCMAKE_BUILD_TYPE=Debug
  RESULT_VARIABLE _rc3a
  OUTPUT_QUIET ERROR_QUIET
)
file(READ "${_b3}/xr_defs.txt" _defs3a)
if(NOT _rc3a EQUAL 0 OR NOT _defs3a MATCHES "(^|;)LIBXR_DEBUG_BUILD(;|$)")
  message(FATAL_ERROR "case3a: expected LIBXR_DEBUG_BUILD on Debug: ${_defs3a}")
endif()
execute_process(
  COMMAND "${CMAKE_COMMAND}" -S "${_consumer}" -B "${_b3}" ${_single_gen_args}
          -DLIBXR_SYSTEM=linux -DLIBXR_DRIVER=linux -DCMAKE_BUILD_TYPE=Release
  RESULT_VARIABLE _rc3b
  OUTPUT_QUIET ERROR_QUIET
)
file(READ "${_b3}/xr_defs.txt" _defs3b)
if(NOT _rc3b EQUAL 0 OR _defs3b MATCHES "LIBXR_DEBUG_BUILD")
  message(
    FATAL_ERROR "case3b: unexpected LIBXR_DEBUG_BUILD after Debug->Release: ${_defs3b}"
  )
endif()

# ----------------------------------------------------------------------------
# Case 4: 多配置生成器（Ninja Multi-Config）默认使用 $<CONFIG:Debug> 且轻量编译单文件验证。
# ----------------------------------------------------------------------------
if(NOT _ninja_exe)
  message(STATUS "Skipping Ninja Multi-Config checks: ninja executable not found")
else()
  set(_b4 "${WORK}/b_multi_config")
  execute_process(
    COMMAND "${CMAKE_COMMAND}" -S "${_consumer}" -B "${_b4}" -G "Ninja Multi-Config"
            -DLIBXR_SYSTEM=linux -DLIBXR_DRIVER=linux
    RESULT_VARIABLE _rc4_cfg
    OUTPUT_VARIABLE _out4
    ERROR_VARIABLE _err4
  )
  if(NOT _rc4_cfg EQUAL 0)
    message(FATAL_ERROR "case4 Ninja Multi-Config configure failed:\n${_out4}\n${_err4}")
  endif()
  file(READ "${_b4}/xr_defs.txt" _defs4)
  if(NOT _defs4 MATCHES "\\$<\\$<CONFIG:Debug>:LIBXR_DEBUG_BUILD>")
    message(FATAL_ERROR "case4: expected multi-config genex in xr_defs: ${_defs4}")
  endif()
  execute_process(
    COMMAND "${CMAKE_COMMAND}" --build "${_b4}" --config Debug --target probe -j 4
    RESULT_VARIABLE _rc4_dbg
    OUTPUT_VARIABLE _o4d
    ERROR_VARIABLE _e4d
  )
  if(NOT _rc4_dbg EQUAL 0)
    message(FATAL_ERROR "case4 Debug build failed:\n${_o4d}\n${_e4d}")
  endif()
  execute_process(
    COMMAND "${CMAKE_COMMAND}" --build "${_b4}" --config Release --target probe -j 4
    RESULT_VARIABLE _rc4_rel
    OUTPUT_VARIABLE _o4r
    ERROR_VARIABLE _e4r
  )
  if(NOT _rc4_rel EQUAL 0)
    message(FATAL_ERROR "case4 Release build failed:\n${_o4r}\n${_e4r}")
  endif()

  # Verify explicit -DLIBXR_DEBUG_BUILD=OFF overrides multi-config Debug too.
  set(_b5 "${WORK}/b_multi_explicit_off")
  execute_process(
    COMMAND "${CMAKE_COMMAND}" -S "${_consumer}" -B "${_b5}" -G "Ninja Multi-Config"
            -DLIBXR_SYSTEM=linux -DLIBXR_DRIVER=linux -DLIBXR_DEBUG_BUILD=OFF
    RESULT_VARIABLE _rc5
    OUTPUT_QUIET ERROR_QUIET
  )
  file(READ "${_b5}/xr_defs.txt" _defs5)
  if(NOT _rc5 EQUAL 0 OR _defs5 MATCHES "LIBXR_DEBUG_BUILD")
    message(
      FATAL_ERROR
        "case5: explicit LIBXR_DEBUG_BUILD=OFF ignored in multi-config: ${_defs5}"
    )
  endif()

  # Verify explicit -DLIBXR_DEBUG_BUILD=ON keeps LIBXR_DEBUG_BUILD defined under --config Release.
  set(_b6 "${WORK}/b_multi_explicit_on")
  execute_process(
    COMMAND
      "${CMAKE_COMMAND}" -S "${_consumer}" -B "${_b6}" -G "Ninja Multi-Config"
      -DLIBXR_SYSTEM=linux -DLIBXR_DRIVER=linux -DLIBXR_DEBUG_BUILD=ON
      -DPROBE_EXPECT_DEBUG_IN_RELEASE=ON
    RESULT_VARIABLE _rc6_cfg
    OUTPUT_VARIABLE _o6c
    ERROR_VARIABLE _e6c
  )
  if(NOT _rc6_cfg EQUAL 0)
    message(FATAL_ERROR "case6 explicit ON configure failed:\n${_o6c}\n${_e6c}")
  endif()
  file(READ "${_b6}/xr_defs.txt" _defs6)
  if(NOT _defs6 MATCHES "(^|;)LIBXR_DEBUG_BUILD(;|$)")
    message(
      FATAL_ERROR
        "case6: explicit LIBXR_DEBUG_BUILD=ON ignored in multi-config: ${_defs6}"
    )
  endif()
  execute_process(
    COMMAND "${CMAKE_COMMAND}" --build "${_b6}" --config Release --target probe -j 4
    RESULT_VARIABLE _rc6_rel
    OUTPUT_VARIABLE _o6r
    ERROR_VARIABLE _e6r
  )
  if(NOT _rc6_rel EQUAL 0)
    message(
      FATAL_ERROR
        "case6 Release build with LIBXR_DEBUG_BUILD=ON failed:\n${_o6r}\n${_e6r}"
    )
  endif()
endif()
