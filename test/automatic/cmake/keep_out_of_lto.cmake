# LTO 防护规则（cmake/keep_out_of_lto.cmake）的内容与行为检查。
# Content and behavior checks for cmake/keep_out_of_lto.cmake.
#
# 用法 / Usage:
#   cmake -DWORK=<dir> -DCHECK=<keep_out_of_lto.cmake> -P test/automatic/cmake/keep_out_of_lto.cmake

cmake_minimum_required(VERSION 3.19)
if(NOT DEFINED WORK OR "${WORK}" STREQUAL "")
  message(FATAL_ERROR "WORK must be set to a dedicated scratch directory.")
endif()
if(NOT DEFINED CHECK OR "${CHECK}" STREQUAL "")
  set(CHECK "${CMAKE_CURRENT_LIST_DIR}/../../../cmake/keep_out_of_lto.cmake")
endif()
get_filename_component(WORK "${WORK}" ABSOLUTE)
get_filename_component(CHECK "${CHECK}" ABSOLUTE)
include("${CMAKE_CURRENT_LIST_DIR}/work_dir_guard.cmake")
xr_prepare_cmake_test_work_dir("${WORK}" "${CMAKE_CURRENT_LIST_DIR}/../../.." WORK)
unset(ENV{CMAKE_POLICY_VERSION_MINIMUM})

set(_gen "${TEST_GENERATOR}")
if("${_gen}" STREQUAL "" AND DEFINED ENV{CMAKE_GENERATOR})
  set(_gen "$ENV{CMAKE_GENERATOR}")
endif()
set(_cfg_gen_args "")
if(NOT "${_gen}" STREQUAL "")
  set(_cfg_gen_args -G "${_gen}")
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
  set(${out_rc} ${_rc} PARENT_SCOPE)
  set(${out_diag} "${_out}\n${_err}" PARENT_SCOPE)
endfunction()

function(_check_cfg label src bin)
  cmake_parse_arguments(PARSE_ARGV 3 _A "EXPECT_FAIL" "MATCH;NO_MATCH" "")
  _run_cfg("${src}" "${bin}" _rc _diag ${_A_UNPARSED_ARGUMENTS})
  if(_A_EXPECT_FAIL)
    if(_rc EQUAL 0)
      message(FATAL_ERROR "${label}: expected configure failure:\n${_diag}")
    endif()
  elseif(NOT _rc EQUAL 0)
    message(FATAL_ERROR "${label}: configure failed (rc=${_rc}):\n${_diag}")
  endif()
  if(DEFINED _A_MATCH AND NOT _diag MATCHES "${_A_MATCH}")
    message(FATAL_ERROR "${label}: missing '${_A_MATCH}' in:\n${_diag}")
  endif()
  if(DEFINED _A_NO_MATCH AND _diag MATCHES "${_A_NO_MATCH}")
    message(FATAL_ERROR "${label}: unexpected '${_A_NO_MATCH}' in:\n${_diag}")
  endif()
endfunction()

# Probe GNU or Clang compiler; skip on MSVC/unsupported hosts.
file(MAKE_DIRECTORY "${WORK}/probe_src")
file(WRITE "${WORK}/probe_src/p.c" "int main(void) { return 0; }\n")
file(
  WRITE "${WORK}/probe_src/CMakeLists.txt"
  "cmake_minimum_required(VERSION 3.19)\nproject(probe LANGUAGES C)\nif(NOT (CMAKE_C_COMPILER_ID MATCHES \"GNU|Clang\"))\n  message(FATAL_ERROR \"NOT_GNU_OR_CLANG: \${CMAKE_C_COMPILER_ID}\")\nendif()\n"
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
  ITEMS sub/wrap.c sub/iface.c sub/normal.c sub/obj.c sub/zero1.c sub/inst.c sub/cond.c
        third_party/kernel/tasks.c custom/manual_wrap.c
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
foreach(_p IN ITEMS zero1 inst cond)
  xr_keep_sources_out_of_lto(\"(^|/)\${_p}\\\\.c$\")
endforeach()
add_library(obj_lib OBJECT sub/obj.c)
add_library(iface_lib INTERFACE)
target_sources(iface_lib INTERFACE \"$<BUILD_INTERFACE:${_s1}/sub/iface.c>\")
add_executable(app
  sub/wrap.c sub/normal.c third_party/kernel/tasks.c \"$<TARGET_OBJECTS:obj_lib>\"
  \"$<0:${_s1}/sub/zero1.c>\" \"$<INSTALL_INTERFACE:sub/inst.c>\" \"$<\$<BOOL:ON>:${_s1}/sub/cond.c>\"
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
_check_cfg(
  case1 "${_s1}" "${WORK}/case1_bin"
  MATCH "CASE1_VERIFIED" NO_MATCH "\\[LibXR\\] Potential LTO flags detected"
)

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

set(_lto_warn "\\[LibXR\\] Potential LTO flags detected")
# 2a: missing REQUIRED warns, matched REQUIRED stays silent, EXTRA does not mask missing_tasks.c
_check_cfg(
  case2a "${_s2}" "${WORK}/case2a_bin"
  MATCH "${_lto_warn}, but '[^']*missing_tasks"
  NO_MATCH "${_lto_warn}, but '[^']*extra_uart"
  -DENABLE_REQ=ON -DTARGET_LTO=ON -DLIBXR_EXTRA_NO_LTO_SOURCES=extra_uart.c
)
# 2b: IGNORE_MISSING silences REQUIRED warnings
_check_cfg(
  case2b "${_s2}" "${WORK}/case2b_bin" NO_MATCH "${_lto_warn}"
  -DENABLE_REQ=ON -DTARGET_LTO=ON -DLIBXR_NO_LTO_IGNORE_MISSING=ON
)
# 2c: non-REQUIRED missing pattern does not warn
_check_cfg(
  case2c "${_s2}" "${WORK}/case2c_bin" NO_MATCH "${_lto_warn}"
  -DENABLE_REQ=OFF -DENABLE_OPT=ON -DTARGET_LTO=ON
)
# 2d: no LTO flags (with isolated env) -> no warning
execute_process(
  COMMAND
    "${CMAKE_COMMAND}" -E env --unset=CFLAGS --unset=CXXFLAGS --unset=LDFLAGS
    "${CMAKE_COMMAND}" -S "${_s2}" -B "${WORK}/case2d_bin" ${_cfg_gen_args}
    -DENABLE_REQ=ON -DTARGET_LTO=OFF -DCMAKE_C_FLAGS= -DCMAKE_CXX_FLAGS=
  RESULT_VARIABLE _rc2d
  OUTPUT_VARIABLE _o2d
  ERROR_VARIABLE _e2d
)
if(NOT _rc2d EQUAL 0 OR "${_o2d}\n${_e2d}" MATCHES "${_lto_warn}")
  message(FATAL_ERROR "case2d: unexpected warning without LTO:\n${_o2d}\n${_e2d}")
endif()

# 2e: INTERFACE library -flto and directory add_compile_options(-flto)
function(_check_2e tag miss body)
  set(_esrc "${WORK}/case2e_${tag}_src")
  file(MAKE_DIRECTORY "${_esrc}")
  file(WRITE "${_esrc}/app.c" "int main(void) { return 0; }\n")
  file(
    WRITE "${_esrc}/CMakeLists.txt"
    "cmake_minimum_required(VERSION 3.19)\nproject(lto_${tag} LANGUAGES C)\ninclude(\"${CHECK}\")\n${body}\n"
  )
  _check_cfg(
    "case2e_${tag}" "${_esrc}" "${WORK}/case2e_${tag}_bin"
    MATCH "${_lto_warn}, but '[^']*${miss}"
  )
endfunction()

_check_2e(
  iface missing_iface
  "add_library(iface_opts INTERFACE)\ntarget_compile_options(iface_opts INTERFACE -flto)\nxr_keep_sources_out_of_lto(\"(^|/)missing_iface\\\\.c$\" REQUIRED)\nadd_executable(app app.c)\ntarget_link_libraries(app PRIVATE iface_opts)"
)
_check_2e(
  dir missing_dir_lto
  "add_compile_options(-flto)\nxr_keep_sources_out_of_lto(\"(^|/)missing_dir_lto\\\\.c$\" REQUIRED)\nadd_executable(app app.c)"
)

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
_check_cfg(case2f "${_s2f}" "${WORK}/case2f_bin" MATCH "CASE2F_POST_EXTRA_OK")

# Case 3: nonexistent file or directory path in LIBXR_EXTRA_NO_LTO_SOURCES -> FATAL_ERROR
_check_cfg(
  case3a "${_s2}" "${WORK}/case3a_bin" EXPECT_FAIL
  MATCH "\\[LibXR\\] LIBXR_EXTRA_NO_LTO_SOURCES does not exist:"
  -DENABLE_REQ=OFF -DLIBXR_EXTRA_NO_LTO_SOURCES=no_such_file.c
)
file(MAKE_DIRECTORY "${_s2}/extra_dir")
_check_cfg(
  case3b "${_s2}" "${WORK}/case3b_bin" EXPECT_FAIL
  MATCH "\\[LibXR\\] LIBXR_EXTRA_NO_LTO_SOURCES path is not an existing file[ \r\n]+\\(directory\\):"
  -DENABLE_REQ=OFF -DLIBXR_EXTRA_NO_LTO_SOURCES=extra_dir
)

# Case 4: real --wrap + -flto build and run regression
file(MAKE_DIRECTORY "${WORK}/lto_probe_src")
file(WRITE "${WORK}/lto_probe_src/p.c" "int main(void) { return 0; }\n")
file(
  WRITE "${WORK}/lto_probe_src/CMakeLists.txt"
  "cmake_minimum_required(VERSION 3.19)\nproject(lto_probe LANGUAGES C)\nadd_executable(p p.c)\ntarget_compile_options(p PRIVATE -O2 -flto)\ntarget_link_options(p PRIVATE -flto)\n"
)
_run_cfg("${WORK}/lto_probe_src" "${WORK}/lto_probe_bin" _lp_cfg _lp_diag)
if(_lp_cfg EQUAL 0)
  execute_process(
    COMMAND "${CMAKE_COMMAND}" --build "${WORK}/lto_probe_bin"
    RESULT_VARIABLE _lp_bld
    OUTPUT_QUIET ERROR_QUIET
  )
  if(_lp_bld EQUAL 0)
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
    _check_cfg(case4 "${_s4}" "${_b4}")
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
endif()

# Case 5: work_dir_guard refuses unmarked non-empty directory and glob metacharacters
foreach(
  _pair IN
  ITEMS "unmarked_nonempty|without \\.libxr_cmake_test_work marker"
        "work[1]|glob metacharacters"
)
  string(REPLACE "|" ";" _parts "${_pair}")
  list(GET _parts 0 _sub)
  list(GET _parts 1 _rx)
  set(_gdir "${WORK}/${_sub}")
  file(MAKE_DIRECTORY "${_gdir}")
  file(WRITE "${_gdir}/keep.txt" "preserve\n")
  execute_process(
    COMMAND "${CMAKE_COMMAND}" "-DWORK=${_gdir}" "-DCHECK=${CHECK}" -P
            "${CMAKE_CURRENT_LIST_DIR}/keep_out_of_lto.cmake"
    RESULT_VARIABLE _rc_g
    OUTPUT_VARIABLE _out_g
    ERROR_VARIABLE _err_g
  )
  if(_rc_g EQUAL 0
     OR NOT "${_out_g}\n${_err_g}" MATCHES "${_rx}"
     OR NOT EXISTS "${_gdir}/keep.txt"
  )
    message(FATAL_ERROR "work_dir_guard failed for ${_sub}:\n${_out_g}\n${_err_g}")
  endif()
endforeach()
