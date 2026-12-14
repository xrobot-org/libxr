# LTO 防护规则（cmake/keep_out_of_lto.cmake）的内容与行为检查。
# Content and behavior checks for cmake/keep_out_of_lto.cmake.
#
# 用法 / Usage:
#   cmake -DWORK=<dir> -DCHECK=<keep_out_of_lto.cmake> -P test/automatic/cmake/keep_out_of_lto.cmake

cmake_minimum_required(VERSION 3.19)
if(NOT DEFINED WORK OR "${WORK}" STREQUAL "")
  message(FATAL_ERROR "WORK must be set to a dedicated scratch directory.")
endif()
include("${CMAKE_CURRENT_LIST_DIR}/work_dir_guard.cmake")
xr_prepare_cmake_test_work_dir("${WORK}" "${CMAKE_CURRENT_LIST_DIR}/../../..")
unset(ENV{CMAKE_POLICY_VERSION_MINIMUM})

set(_parent_gen "")
if(DEFINED TEST_GENERATOR)
  set(_parent_gen "${TEST_GENERATOR}")
endif()
if("${_parent_gen}" STREQUAL "" AND DEFINED ENV{CMAKE_GENERATOR})
  set(_parent_gen "$ENV{CMAKE_GENERATOR}")
endif()
set(_cfg_gen_args "")
if(NOT "${_parent_gen}" STREQUAL "")
  set(_cfg_gen_args -G "${_parent_gen}")
  if(DEFINED TEST_MAKE_PROGRAM AND NOT "${TEST_MAKE_PROGRAM}" STREQUAL "")
    list(APPEND _cfg_gen_args "-DCMAKE_MAKE_PROGRAM=${TEST_MAKE_PROGRAM}")
  endif()
endif()

function(_run_cfg src bin out_rc out_diag)
  execute_process(
    COMMAND "${CMAKE_COMMAND}" -S "${src}" -B "${bin}" ${_cfg_gen_args} ${ARGN}
    RESULT_VARIABLE _rc
    OUTPUT_VARIABLE _out
    ERROR_VARIABLE _err
  )
  set(${out_rc}
      ${_rc}
      PARENT_SCOPE
  )
  set(${out_diag}
      "${_out}\n${_err}"
      PARENT_SCOPE
  )
endfunction()

# Probe GNU or Clang compiler; skip on MSVC/unsupported hosts.
file(MAKE_DIRECTORY "${WORK}/probe_src")
file(WRITE "${WORK}/probe_src/p.c" "int main(void) { return 0; }\n")
file(
  WRITE "${WORK}/probe_src/CMakeLists.txt"
  "cmake_minimum_required(VERSION 3.19)
project(probe LANGUAGES C)
if(NOT (CMAKE_C_COMPILER_ID MATCHES \"GNU|Clang\"))
  message(FATAL_ERROR \"NOT_GNU_OR_CLANG: \${CMAKE_C_COMPILER_ID}\")
endif()"
)
_run_cfg("${WORK}/probe_src" "${WORK}/probe_bin" _probe_rc _probe_diag)
if(NOT _probe_rc EQUAL 0 AND _probe_diag MATCHES "NOT_GNU_OR_CLANG")
  message(STATUS "Skipping keep_out_of_lto test: requires GNU or Clang compiler.")
  return()
endif()

# Case 1: 普通路径、深层 tasks.c、$<BUILD_INTERFACE:...>、跳过表达式、LIBXR_EXTRA_NO_LTO_SOURCES
set(_s1 "${WORK}/case1_src")
file(MAKE_DIRECTORY "${_s1}/sub" "${_s1}/third_party/kernel" "${_s1}/custom")
foreach(
  _f IN
  ITEMS sub/wrap.c
        sub/iface.c
        sub/normal.c
        sub/obj.c
        sub/zero1.c
        sub/inst.c
        sub/cond.c
        third_party/kernel/tasks.c
        custom/manual_wrap.c
)
  file(WRITE "${_s1}/${_f}" "int fn(void) { return 0; }\n")
endforeach()
file(
  WRITE "${_s1}/CMakeLists.txt"
  "cmake_minimum_required(VERSION 3.19)
project(case1 LANGUAGES C)
include(\"${CHECK}\")
set(LIBXR_EXTRA_NO_LTO_SOURCES \"custom/manual_wrap.c\")
foreach(_p IN ITEMS wrap iface tasks)
  xr_keep_sources_out_of_lto(\"(^|/)\${_p}\\\\.c$\" REQUIRED)
endforeach()
xr_keep_sources_out_of_lto(\"(^|/)zero1\\\\.c$\")
xr_keep_sources_out_of_lto(\"(^|/)inst\\\\.c$\")
xr_keep_sources_out_of_lto(\"(^|/)cond\\\\.c$\")
add_library(obj_lib OBJECT sub/obj.c)
add_library(iface_lib INTERFACE)
target_sources(iface_lib INTERFACE \"$<BUILD_INTERFACE:${_s1}/sub/iface.c>\")
add_executable(app
  sub/wrap.c sub/normal.c third_party/kernel/tasks.c
  \"$<TARGET_OBJECTS:obj_lib>\"
  \"$<0:${_s1}/sub/zero1.c>\"
  \"$<INSTALL_INTERFACE:sub/inst.c>\"
  \"$<$<BOOL:ON>:${_s1}/sub/cond.c>\"
)
target_compile_options(app PRIVATE -flto)
target_link_libraries(app PRIVATE iface_lib)
function(_verify_opts)
  foreach(_f IN ITEMS sub/wrap.c sub/iface.c third_party/kernel/tasks.c custom/manual_wrap.c)
    get_source_file_property(_opts \"${_s1}/\${_f}\" COMPILE_OPTIONS)
    if(NOT \"-fno-lto\" IN_LIST _opts)
      message(FATAL_ERROR \"case1: missing -fno-lto on \${_f}: \${_opts}\")
    endif()
  endforeach()
  foreach(_f IN ITEMS sub/normal.c sub/obj.c sub/zero1.c sub/inst.c sub/cond.c)
    get_source_file_property(_opts \"${_s1}/\${_f}\" COMPILE_OPTIONS)
    if(_opts AND \"-fno-lto\" IN_LIST _opts)
      message(FATAL_ERROR \"case1: unexpected -fno-lto on \${_f}: \${_opts}\")
    endif()
  endforeach()
  message(STATUS \"CASE1_VERIFIED\")
endfunction()
cmake_language(DEFER CALL _verify_opts)"
)
_run_cfg("${_s1}" "${WORK}/case1_bin" _rc1 _diag1)
if(NOT _rc1 EQUAL 0
   OR NOT _diag1 MATCHES "CASE1_VERIFIED"
   OR _diag1 MATCHES "\\[LibXR\\] Potential LTO flags detected"
)
  message(FATAL_ERROR "case1 failed (rc=${_rc1}):\n${_diag1}")
endif()

# Case 2: REQUIRED 告警、IGNORE_MISSING、非 LTO 环境、INTERFACE/目录 LTO 及零内置规则后置 EXTRA
set(_s2 "${WORK}/case2_src")
file(MAKE_DIRECTORY "${_s2}")
file(WRITE "${_s2}/main.cpp" "int main() { return 0; }\n")
file(WRITE "${_s2}/extra_uart.c" "int extra_uart(void) { return 0; }\n")
file(
  WRITE "${_s2}/CMakeLists.txt"
  "cmake_minimum_required(VERSION 3.19)
project(case2 LANGUAGES C CXX)
include(\"${CHECK}\")
option(ENABLE_REQ \"\" ON)
option(ENABLE_OPT \"\" OFF)
option(TARGET_LTO \"\" OFF)
if(ENABLE_REQ)
  xr_keep_sources_out_of_lto(\"(^|/)missing_tasks\\\\.c$\" REQUIRED)
  xr_keep_sources_out_of_lto(\"(^|/)extra_uart\\\\.c$\" REQUIRED)
endif()
if(ENABLE_OPT)
  xr_keep_sources_out_of_lto(\"(^|/)optional_hal_pcd\\\\.c$\")
endif()
_xr_ensure_no_lto_deferred()
add_executable(app main.cpp extra_uart.c)
if(TARGET_LTO)
  target_compile_options(app PRIVATE -flto)
endif()"
)

# 2a: missing REQUIRED warns, matched REQUIRED stays silent, EXTRA does not mask missing_tasks.c
_run_cfg(
  "${_s2}"
  "${WORK}/case2a_bin"
  _rc2a
  _diag2a
  -DENABLE_REQ=ON
  -DTARGET_LTO=ON
  -DLIBXR_EXTRA_NO_LTO_SOURCES=extra_uart.c
)
if(NOT _rc2a EQUAL 0
   OR NOT _diag2a MATCHES "\\[LibXR\\] Potential LTO flags detected, but '[^']*missing_tasks"
   OR _diag2a MATCHES "\\[LibXR\\] Potential LTO flags detected, but '[^']*extra_uart"
)
  message(FATAL_ERROR "case2a failed:\n${_diag2a}")
endif()

# 2b: IGNORE_MISSING silences REQUIRED warnings
_run_cfg(
  "${_s2}"
  "${WORK}/case2b_bin"
  _rc2b
  _diag2b
  -DENABLE_REQ=ON
  -DTARGET_LTO=ON
  -DLIBXR_NO_LTO_IGNORE_MISSING=ON
)
if(NOT _rc2b EQUAL 0 OR _diag2b MATCHES "\\[LibXR\\] Potential LTO flags detected")
  message(FATAL_ERROR "case2b: IGNORE_MISSING did not silence warning:\n${_diag2b}")
endif()

# 2c: non-REQUIRED missing pattern does not warn
_run_cfg(
  "${_s2}"
  "${WORK}/case2c_bin"
  _rc2c
  _diag2c
  -DENABLE_REQ=OFF
  -DENABLE_OPT=ON
  -DTARGET_LTO=ON
)
if(NOT _rc2c EQUAL 0 OR _diag2c MATCHES "\\[LibXR\\] Potential LTO flags detected")
  message(FATAL_ERROR "case2c: unexpected warning for non-REQUIRED:\n${_diag2c}")
endif()

# 2d: no LTO flags (with isolated env) -> no warning
foreach(_ev IN ITEMS CFLAGS CXXFLAGS LDFLAGS)
  set(_had_${_ev} FALSE)
  if(DEFINED ENV{${_ev}})
    set(_had_${_ev} TRUE)
    set(_saved_${_ev} "$ENV{${_ev}}")
    unset(ENV{${_ev}})
  endif()
endforeach()
_run_cfg(
  "${_s2}"
  "${WORK}/case2d_bin"
  _rc2d
  _diag2d
  -DENABLE_REQ=ON
  -DTARGET_LTO=OFF
  -DCMAKE_C_FLAGS=
  -DCMAKE_CXX_FLAGS=
)
foreach(_ev IN ITEMS CFLAGS CXXFLAGS LDFLAGS)
  if(_had_${_ev})
    set(ENV{${_ev}} "${_saved_${_ev}}")
  endif()
endforeach()
if(NOT _rc2d EQUAL 0 OR _diag2d MATCHES "\\[LibXR\\] Potential LTO flags detected")
  message(FATAL_ERROR "case2d: unexpected warning without LTO:\n${_diag2d}")
endif()

# 2e: INTERFACE library -flto and directory add_compile_options(-flto)
set(_s2e_iface "${WORK}/case2e_iface_src")
file(MAKE_DIRECTORY "${_s2e_iface}")
file(WRITE "${_s2e_iface}/app.c" "int main(void) { return 0; }\n")
file(
  WRITE "${_s2e_iface}/CMakeLists.txt"
  "cmake_minimum_required(VERSION 3.19)\nproject(iface_lto LANGUAGES C)\ninclude(\"${CHECK}\")\nadd_library(iface_opts INTERFACE)\ntarget_compile_options(iface_opts INTERFACE -flto)\nxr_keep_sources_out_of_lto(\"(^|/)missing_iface\\\\.c$\" REQUIRED)\nadd_executable(app app.c)\ntarget_link_libraries(app PRIVATE iface_opts)\n"
)
_run_cfg("${_s2e_iface}" "${WORK}/case2e_iface_bin" _rc2ei _diag2ei)
if(NOT _rc2ei EQUAL 0
   OR NOT _diag2ei MATCHES "\\[LibXR\\] Potential LTO flags detected, but '[^']*missing_iface"
)
  message(FATAL_ERROR "case2e INTERFACE -flto failed:\n${_diag2ei}")
endif()

set(_s2e_dir "${WORK}/case2e_dir_src")
file(MAKE_DIRECTORY "${_s2e_dir}")
file(WRITE "${_s2e_dir}/app.c" "int main(void) { return 0; }\n")
file(
  WRITE "${_s2e_dir}/CMakeLists.txt"
  "cmake_minimum_required(VERSION 3.19)\nproject(dir_lto LANGUAGES C)\nadd_compile_options(-flto)\ninclude(\"${CHECK}\")\nxr_keep_sources_out_of_lto(\"(^|/)missing_dir_lto\\\\.c$\" REQUIRED)\nadd_executable(app app.c)\n"
)
_run_cfg("${_s2e_dir}" "${WORK}/case2e_dir_bin" _rc2ed _diag2ed)
if(NOT _rc2ed EQUAL 0
   OR NOT _diag2ed MATCHES "\\[LibXR\\] Potential LTO flags detected, but '[^']*missing_dir_lto"
)
  message(FATAL_ERROR "case2e dir -flto failed:\n${_diag2ed}")
endif()

# 2f: zero built-in xr_keep_sources_out_of_lto calls + post-setup LIBXR_EXTRA_NO_LTO_SOURCES
set(_s2f "${WORK}/case2f_src")
file(MAKE_DIRECTORY "${_s2f}/bsp")
file(WRITE "${_s2f}/bsp/app.c" "int main(void) { return 0; }\n")
file(WRITE "${_s2f}/bsp/post_extra.c" "int post_extra(void) { return 0; }\n")
file(
  WRITE "${_s2f}/CMakeLists.txt"
  "cmake_minimum_required(VERSION 3.19)\nproject(nested_post_extra LANGUAGES C)\nadd_subdirectory(bsp)\nfunction(_v2f)\n  get_source_file_property(_o \"\${CMAKE_CURRENT_SOURCE_DIR}/bsp/post_extra.c\" TARGET_DIRECTORY app COMPILE_OPTIONS)\n  if(NOT \"-fno-lto\" IN_LIST _o)\n    message(FATAL_ERROR \"case2f missing -fno-lto on bsp/post_extra.c: \${_o}\")\n  endif()\n  message(STATUS \"CASE2F_POST_EXTRA_OK\")\nendfunction()\ncmake_language(DEFER CALL _v2f)\n"
)
file(
  WRITE "${_s2f}/bsp/CMakeLists.txt"
  "include(\"${CHECK}\")\n_xr_ensure_no_lto_deferred()\nadd_executable(app app.c post_extra.c)\nset(LIBXR_EXTRA_NO_LTO_SOURCES bsp/post_extra.c)\n"
)
_run_cfg("${_s2f}" "${WORK}/case2f_bin" _rc2f _diag2f)
if(NOT _rc2f EQUAL 0 OR NOT _diag2f MATCHES "CASE2F_POST_EXTRA_OK")
  message(FATAL_ERROR "case2f failed:\n${_diag2f}")
endif()

# Case 3: nonexistent file or directory path in LIBXR_EXTRA_NO_LTO_SOURCES -> FATAL_ERROR
_run_cfg(
  "${_s2}"
  "${WORK}/case3a_bin"
  _rc3a
  _diag3a
  -DENABLE_REQ=OFF
  -DLIBXR_EXTRA_NO_LTO_SOURCES=no_such_file.c
)
if(_rc3a EQUAL 0 OR NOT _diag3a MATCHES "\\[LibXR\\] LIBXR_EXTRA_NO_LTO_SOURCES does not exist:")
  message(FATAL_ERROR "case3a expected FATAL_ERROR for missing extra file:\n${_diag3a}")
endif()

file(MAKE_DIRECTORY "${_s2}/extra_dir")
_run_cfg(
  "${_s2}"
  "${WORK}/case3b_bin"
  _rc3b
  _diag3b
  -DENABLE_REQ=OFF
  -DLIBXR_EXTRA_NO_LTO_SOURCES=extra_dir
)
if(_rc3b EQUAL 0
   OR NOT _diag3b MATCHES
      "\\[LibXR\\] LIBXR_EXTRA_NO_LTO_SOURCES path is not an existing file[ \r\n]+\\(directory\\):"
)
  message(FATAL_ERROR "case3b expected FATAL_ERROR for directory path:\n${_diag3b}")
endif()

# Case 4: real --wrap + -flto build and run regression
file(MAKE_DIRECTORY "${WORK}/lto_probe_src")
file(WRITE "${WORK}/lto_probe_src/p.c" "int main(void) { return 0; }\n")
file(
  WRITE "${WORK}/lto_probe_src/CMakeLists.txt"
  "cmake_minimum_required(VERSION 3.19)\nproject(lto_probe LANGUAGES C)\nadd_executable(p p.c)\ntarget_compile_options(p PRIVATE -O2 -flto)\ntarget_link_options(p PRIVATE -flto)\n"
)
_run_cfg("${WORK}/lto_probe_src" "${WORK}/lto_probe_bin" _lp_cfg _lp_diag)
set(_host_lto FALSE)
if(_lp_cfg EQUAL 0)
  execute_process(
    COMMAND "${CMAKE_COMMAND}" --build "${WORK}/lto_probe_bin"
    RESULT_VARIABLE _lp_bld
    OUTPUT_QUIET ERROR_QUIET
  )
  if(_lp_bld EQUAL 0)
    set(_host_lto TRUE)
  endif()
endif()

if(_host_lto)
  set(_s4 "${WORK}/case4_src")
  set(_b4 "${WORK}/case4_bin")
  file(MAKE_DIRECTORY "${_s4}")
  file(WRITE "${_s4}/wrapped.c" "int target_tick(void) { return 1; }\n")
  file(
    WRITE "${_s4}/wrapper.c"
    "extern int __real_target_tick(void);\nint __wrap_target_tick(void) { return __real_target_tick() + 41; }\n"
  )
  file(
    WRITE "${_s4}/main.c"
    "extern int target_tick(void);\nint main(void) { return target_tick() == 42 ? 0 : 1; }\n"
  )
  file(
    WRITE "${_s4}/CMakeLists.txt"
    "cmake_minimum_required(VERSION 3.19)\nproject(case4 LANGUAGES C)\ninclude(\"${CHECK}\")\nxr_keep_sources_out_of_lto(\"(^|/)wrapped\\\\.c$\" REQUIRED)\nxr_keep_sources_out_of_lto(\"(^|/)wrapper\\\\.c$\" REQUIRED)\nadd_executable(wrap_lto_test main.c wrapped.c wrapper.c)\ntarget_compile_options(wrap_lto_test PRIVATE -O2 -flto)\ntarget_link_options(wrap_lto_test PRIVATE -flto -Wl,--wrap=target_tick)\nadd_custom_target(run_wrap_lto_test COMMAND \$<TARGET_FILE:wrap_lto_test> DEPENDS wrap_lto_test)\n"
  )
  _run_cfg("${_s4}" "${_b4}" _rc4_cfg _diag4_cfg)
  if(NOT _rc4_cfg EQUAL 0)
    message(FATAL_ERROR "case4 configure failed:\n${_diag4_cfg}")
  endif()
  execute_process(
    COMMAND "${CMAKE_COMMAND}" --build "${_b4}" --target run_wrap_lto_test
    RESULT_VARIABLE _rc4_run
    OUTPUT_VARIABLE _o4b
    ERROR_VARIABLE _e4b
  )
  if(NOT _rc4_run EQUAL 0)
    message(FATAL_ERROR "case4 build/run failed:\n${_o4b}\n${_e4b}")
  endif()
endif()

# Case 5: work_dir_guard refuses unmarked non-empty directory and glob metacharacters
set(_guard_dir "${WORK}/unmarked_nonempty")
file(MAKE_DIRECTORY "${_guard_dir}")
file(WRITE "${_guard_dir}/keep.txt" "preserve\n")
execute_process(
  COMMAND "${CMAKE_COMMAND}" "-DWORK=${_guard_dir}" "-DCHECK=${CHECK}" -P
          "${CMAKE_CURRENT_LIST_DIR}/keep_out_of_lto.cmake"
  RESULT_VARIABLE _rc_guard
  OUTPUT_VARIABLE _out_guard
  ERROR_VARIABLE _err_guard
)
if(_rc_guard EQUAL 0
   OR NOT "${_out_guard}\n${_err_guard}" MATCHES "without \\.libxr_cmake_test_work marker"
   OR NOT EXISTS "${_guard_dir}/keep.txt"
)
  message(
    FATAL_ERROR
      "work_dir_guard failed to protect unmarked non-empty WORK dir:\n${_out_guard}\n${_err_guard}"
  )
endif()

set(_glob_dir "${WORK}/work[1]")
file(MAKE_DIRECTORY "${_glob_dir}")
file(WRITE "${_glob_dir}/keep.txt" "preserve\n")
execute_process(
  COMMAND "${CMAKE_COMMAND}" "-DWORK=${_glob_dir}" "-DCHECK=${CHECK}" -P
          "${CMAKE_CURRENT_LIST_DIR}/keep_out_of_lto.cmake"
  RESULT_VARIABLE _rc_glob
  OUTPUT_VARIABLE _out_glob
  ERROR_VARIABLE _err_glob
)
if(_rc_glob EQUAL 0
   OR NOT "${_out_glob}\n${_err_glob}" MATCHES "glob metacharacters"
   OR NOT EXISTS "${_glob_dir}/keep.txt"
)
  message(
    FATAL_ERROR
      "work_dir_guard failed to protect bracketed WORK dir:\n${_out_glob}\n${_err_glob}"
  )
endif()
