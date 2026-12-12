# LTO 防护规则（cmake/keep_out_of_lto.cmake）的内容与行为检查。
# Content and behavior checks for cmake/keep_out_of_lto.cmake.
#
# 用法 / Usage:
#   cmake -DWORK=<dir> -DCHECK=<keep_out_of_lto.cmake> -P test/automatic/cmake/keep_out_of_lto.cmake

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

function(_run_cfg src bin out_rc out_diag)
  execute_process(
    COMMAND "${CMAKE_COMMAND}" -S "${src}" -B "${bin}" ${ARGN}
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

# Case 1: 普通路径、深层 tasks.c、INTERFACE_SOURCES、条件 genex、跳过表达式、LIBXR_EXTRA_NO_LTO_SOURCES
set(_s1 "${WORK}/case1_src")
file(MAKE_DIRECTORY "${_s1}/sub/debug" "${_s1}/third_party/kernel" "${_s1}/custom")
foreach(
  _f IN
  ITEMS sub/wrap.c
        sub/iface.c
        sub/cond.c
        sub/nested.c
        sub/trail.c
        sub/prefixed.c
        sub/debug/frag.c
        sub/frag.c
        sub/multi1.c
        sub/multi2.c
        sub/mix_ok.c
        sub/mix_dbg.c
        sub/mix_a.c
        sub/mix_b.c
        sub/normal.c
        sub/obj.c
        sub/zero1.c
        sub/zero2.c
        sub/zero3.c
        sub/inst.c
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
foreach(_p IN ITEMS wrap iface cond nested trail prefixed frag multi1 multi2 mix_ok mix_dbg mix_a mix_b tasks)
  xr_keep_sources_out_of_lto(\"(^|/)\${_p}\\\\.c$\" REQUIRED)
endforeach()
xr_keep_sources_out_of_lto(\"(^|/)zero[123]\\\\.c$\")
xr_keep_sources_out_of_lto(\"(^|/)inst\\\\.c$\")
add_library(obj_lib OBJECT sub/obj.c)
add_library(iface_lib INTERFACE)
target_sources(iface_lib INTERFACE \"$<BUILD_INTERFACE:${_s1}/sub/iface.c>\")
add_executable(app
  sub/wrap.c sub/normal.c third_party/kernel/tasks.c
  \"$<TARGET_OBJECTS:obj_lib>\"
  \"$<0:${_s1}/sub/zero1.c;${_s1}/sub/zero2.c;${_s1}/sub/zero3.c>\"
  \"$<INSTALL_INTERFACE:sub/inst.c>\"
  \"$<BUILD_INTERFACE:${_s1}/sub/multi1.c;${_s1}/sub/multi2.c>\"
  \"$<BUILD_INTERFACE:$<TARGET_PROPERTY:unknown>;${_s1}/sub/mix_ok.c;$<$<CONFIG:Debug>:${_s1}/sub/mix_dbg.c>>\"
  \"$<BUILD_INTERFACE:$<$<CONFIG:Debug>:${_s1}/sub/mix_a.c;${_s1}/sub/mix_b.c>;$<TARGET_PROPERTY:unknown>>\"
  \"$<$<BOOL:ON>:${_s1}/sub/cond.c>\"
  \"$<$<AND:$<BOOL:ON>,$<BOOL:1>>:$<BUILD_INTERFACE:${_s1}/sub/nested.c>>\"
  \"$<BUILD_INTERFACE:$<1:${_s1}/sub/trail.c>;>\"
  \"${_s1}/sub/$<1:prefixed.c>\"
  \"${_s1}/sub/$<$<CONFIG:Debug>:debug/>frag.c\"
)
target_compile_options(app PRIVATE -flto)
target_link_libraries(app PRIVATE iface_lib)
function(_verify_opts)
  foreach(_f IN ITEMS sub/wrap.c sub/iface.c sub/cond.c sub/nested.c sub/trail.c sub/prefixed.c sub/debug/frag.c sub/frag.c sub/multi1.c sub/multi2.c sub/mix_ok.c sub/mix_dbg.c sub/mix_a.c sub/mix_b.c third_party/kernel/tasks.c custom/manual_wrap.c)
    get_source_file_property(_opts \"${_s1}/\${_f}\" COMPILE_OPTIONS)
    if(NOT \"-fno-lto\" IN_LIST _opts)
      message(FATAL_ERROR \"case1: missing -fno-lto on \${_f}: \${_opts}\")
    endif()
  endforeach()
  foreach(_f IN ITEMS sub/normal.c sub/obj.c sub/zero1.c sub/zero2.c sub/zero3.c sub/inst.c)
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

# Case 2 & Case 3: 逐条 REQUIRED 告警、LIBXR_EXTRA_NO_LTO_SOURCES 不屏蔽缺失、IGNORE_MISSING、不存在报错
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
add_executable(app main.cpp extra_uart.c)
if(TARGET_LTO)
  target_compile_options(app PRIVATE -flto)
endif()"
)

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
   OR NOT _diag2a MATCHES
      "\\[LibXR\\] Potential LTO flags detected, but '[^']*missing_tasks"
   OR _diag2a MATCHES "\\[LibXR\\] Potential LTO flags detected, but '[^']*extra_uart"
)
  message(FATAL_ERROR "case2a failed:\n${_diag2a}")
endif()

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

_run_cfg("${_s2}" "${WORK}/case2d_bin" _rc2d _diag2d -DENABLE_REQ=ON -DTARGET_LTO=OFF)
if(NOT _rc2d EQUAL 0 OR _diag2d MATCHES "\\[LibXR\\] Potential LTO flags detected")
  message(FATAL_ERROR "case2d: unexpected warning without LTO:\n${_diag2d}")
endif()

# Case 2e: 顶层 LANGUAGES NONE + 子目录启用编译器、CMAKE_C_FLAGS=-flto 及普通变量 EXTRA 均应生效
set(_s2e "${WORK}/case2e_src")
file(MAKE_DIRECTORY "${_s2e}/sub")
file(WRITE "${_s2e}/sub/app.c" "int main(void) { return 0; }\n")
file(WRITE "${_s2e}/sub_extra.c" "int sub_extra(void) { return 0; }\n")
file(
  WRITE "${_s2e}/CMakeLists.txt"
  "cmake_minimum_required(VERSION 3.19)\nproject(super LANGUAGES NONE)\nadd_subdirectory(sub)\nfunction(_v2e)\n  get_source_file_property(_o \"\${CMAKE_CURRENT_SOURCE_DIR}/sub_extra.c\" COMPILE_OPTIONS)\n  if(NOT \"-fno-lto\" IN_LIST _o)\n    message(FATAL_ERROR \"case2e missing -fno-lto on sub_extra.c: \${_o}\")\n  endif()\n  message(STATUS \"CASE2E_EXTRA_OK\")\nendfunction()\ncmake_language(DEFER CALL _v2e)\n"
)
file(
  WRITE "${_s2e}/sub/CMakeLists.txt"
  "project(sub LANGUAGES C)\nset(CMAKE_C_FLAGS \"\${CMAKE_C_FLAGS} -flto\")\ninclude(\"${CHECK}\")\nset(LIBXR_EXTRA_NO_LTO_SOURCES sub_extra.c)\nxr_keep_sources_out_of_lto(\"(^|/)missing_tasks\\\\.c$\" REQUIRED)\nadd_executable(app app.c)\n"
)
_run_cfg("${_s2e}" "${WORK}/case2e_bin" _rc2e _diag2e)
if(NOT _rc2e EQUAL 0
   OR NOT _diag2e MATCHES
      "\\[LibXR\\] Potential LTO flags detected, but '[^']*missing_tasks"
   OR NOT _diag2e MATCHES "CASE2E_EXTRA_OK"
)
  message(FATAL_ERROR "case2e failed under LANGUAGES NONE superbuild:\n${_diag2e}")
endif()

# Case 2f: INTERFACE 库 -flto 与目录级 add_compile_options(-flto) 均应触发 REQUIRED 告警
set(_s2f "${WORK}/case2f_src")
file(MAKE_DIRECTORY "${_s2f}")
file(WRITE "${_s2f}/app.c" "int main(void) { return 0; }\n")
file(
  WRITE "${_s2f}/CMakeLists.txt"
  "cmake_minimum_required(VERSION 3.19)\nproject(iface_lto LANGUAGES C)\ninclude(\"${CHECK}\")\nadd_library(iface_opts INTERFACE)\ntarget_compile_options(iface_opts INTERFACE -flto)\nxr_keep_sources_out_of_lto(\"(^|/)missing_tasks\\\\.c$\" REQUIRED)\nadd_executable(app app.c)\ntarget_link_libraries(app PRIVATE iface_opts)\n"
)
_run_cfg("${_s2f}" "${WORK}/case2f_bin" _rc2f _diag2f)
if(NOT _rc2f EQUAL 0
   OR NOT _diag2f MATCHES
      "\\[LibXR\\] Potential LTO flags detected, but '[^']*missing_tasks"
)
  message(
    FATAL_ERROR "case2f failed to detect INTERFACE_COMPILE_OPTIONS -flto:\n${_diag2f}"
  )
endif()
# Case 2g: 目录级 add_compile_options(-flto) 应触发 REQUIRED 告警
set(_s2g "${WORK}/case2g_src")
file(MAKE_DIRECTORY "${_s2g}")
file(WRITE "${_s2g}/app.c" "int main(void) { return 0; }\n")
file(
  WRITE "${_s2g}/CMakeLists.txt"
  "cmake_minimum_required(VERSION 3.19)\nproject(dir_lto LANGUAGES C)\nadd_compile_options(-flto)\ninclude(\"${CHECK}\")\nxr_keep_sources_out_of_lto(\"(^|/)missing_dir_lto\\\\.c$\" REQUIRED)\nadd_executable(app app.c)\n"
)
_run_cfg("${_s2g}" "${WORK}/case2g_bin" _rc2g _diag2g)
if(NOT _rc2g EQUAL 0
   OR NOT _diag2g MATCHES
      "\\[LibXR\\] Potential LTO flags detected, but '[^']*missing_dir_lto"
)
  message(FATAL_ERROR "case2g failed:\n${_diag2g}")
endif()

# Case 2h: 嵌套子目录在零 xr_keep_sources_out_of_lto 调用时后置 LIBXR_EXTRA_NO_LTO_SOURCES 仍须生效
set(_s2h "${WORK}/case2h_src")
file(MAKE_DIRECTORY "${_s2h}/bsp")
file(WRITE "${_s2h}/bsp/app.c" "int main(void) { return 0; }\n")
file(WRITE "${_s2h}/bsp/post_extra.c" "int post_extra(void) { return 0; }\n")
file(
  WRITE "${_s2h}/CMakeLists.txt"
  "cmake_minimum_required(VERSION 3.19)\nproject(nested_post_extra LANGUAGES C)\nadd_subdirectory(bsp)\nfunction(_v2h)\n  get_source_file_property(_o \"\${CMAKE_CURRENT_SOURCE_DIR}/bsp/post_extra.c\" TARGET_DIRECTORY app COMPILE_OPTIONS)\n  if(NOT \"-fno-lto\" IN_LIST _o)\n    message(FATAL_ERROR \"case2h missing -fno-lto on bsp/post_extra.c: \${_o}\")\n  endif()\n  message(STATUS \"CASE2H_POST_EXTRA_OK\")\nendfunction()\ncmake_language(DEFER CALL _v2h)\n"
)
file(
  WRITE "${_s2h}/bsp/CMakeLists.txt"
  "include(\"${CHECK}\")\n_xr_ensure_no_lto_deferred()\nadd_executable(app app.c post_extra.c)\nset(LIBXR_EXTRA_NO_LTO_SOURCES bsp/post_extra.c)\n"
)
_run_cfg("${_s2h}" "${WORK}/case2h_bin" _rc2h _diag2h)
if(NOT _rc2h EQUAL 0 OR NOT _diag2h MATCHES "CASE2H_POST_EXTRA_OK")
  message(FATAL_ERROR "case2h failed:\n${_diag2h}")
endif()

# Case 2i: 嵌套子目录通过普通变量设置 LIBXR_NO_LTO_IGNORE_MISSING=ON 应屏蔽顶层 DEFER 告警
set(_s2i "${WORK}/case2i_src")
file(MAKE_DIRECTORY "${_s2i}/bsp")
file(WRITE "${_s2i}/bsp/app.c" "int main(void) { return 0; }\n")
file(
  WRITE "${_s2i}/CMakeLists.txt"
  "cmake_minimum_required(VERSION 3.19)\nproject(nested_ignore_missing LANGUAGES C)\nadd_subdirectory(bsp)\n"
)
file(
  WRITE "${_s2i}/bsp/CMakeLists.txt"
  "set(LIBXR_NO_LTO_IGNORE_MISSING ON)\ninclude(\"${CHECK}\")\nxr_keep_sources_out_of_lto(\"(^|/)missing_nested\\\\.c$\" REQUIRED)\nadd_executable(app app.c)\ntarget_compile_options(app PRIVATE -flto)\n"
)
_run_cfg("${_s2i}" "${WORK}/case2i_bin" _rc2i _diag2i)
if(NOT _rc2i EQUAL 0 OR _diag2i MATCHES "\\[LibXR\\] Potential LTO flags detected")
  message(
    FATAL_ERROR "case2i failed to honor nested LIBXR_NO_LTO_IGNORE_MISSING:\n${_diag2i}"
  )
endif()

# Case 2j: 带引号的 SHELL:"-flto" 仍应触发 REQUIRED 告警
set(_s2j "${WORK}/case2j_src")
file(MAKE_DIRECTORY "${_s2j}")
file(WRITE "${_s2j}/app.c" "int main(void) { return 0; }\n")
file(
  WRITE "${_s2j}/CMakeLists.txt"
  "cmake_minimum_required(VERSION 3.19)\nproject(shell_quoted_lto LANGUAGES C)\ninclude(\"${CHECK}\")\nxr_keep_sources_out_of_lto(\"(^|/)missing_shell_lto\\\\.c$\" REQUIRED)\nadd_executable(app app.c)\ntarget_compile_options(app PRIVATE [=[SHELL:\"-flto\"]=])\n"
)
_run_cfg("${_s2j}" "${WORK}/case2j_bin" _rc2j _diag2j)
if(NOT _rc2j EQUAL 0
   OR NOT _diag2j MATCHES
      "\\[LibXR\\] Potential LTO flags detected, but '[^']*missing_shell_lto"
)
  message(FATAL_ERROR "case2j failed to detect SHELL:\"-flto\":\n${_diag2j}")
endif()

# Case 2k: add_custom_command(OUTPUT gen_tasks.c) 相对路径生成源码位于构建目录而非源码目录
set(_s2k "${WORK}/case2k_src")
file(MAKE_DIRECTORY "${_s2k}")
file(WRITE "${_s2k}/tmpl.c" "int gen_tasks(void) { return 0; }\n")
file(
  WRITE "${_s2k}/CMakeLists.txt"
  "cmake_minimum_required(VERSION 3.19)\nproject(generated_src_lto LANGUAGES C)\ninclude(\"${CHECK}\")\nadd_custom_command(OUTPUT gen_tasks.c COMMAND \${CMAKE_COMMAND} -E copy \${CMAKE_CURRENT_SOURCE_DIR}/tmpl.c \${CMAKE_CURRENT_BINARY_DIR}/gen_tasks.c)\nadd_library(gen_lib STATIC gen_tasks.c)\ntarget_compile_options(gen_lib PRIVATE -flto)\nxr_keep_sources_out_of_lto(\"(^|/)gen_tasks\\\\.c$\" REQUIRED)\nfunction(_v2k)\n  get_source_file_property(_o \"\${CMAKE_CURRENT_BINARY_DIR}/gen_tasks.c\" TARGET_DIRECTORY gen_lib COMPILE_OPTIONS)\n  if(NOT \"-fno-lto\" IN_LIST _o)\n    message(FATAL_ERROR \"case2k missing -fno-lto on generated binary-dir source: \${_o}\")\n  endif()\n  message(STATUS \"CASE2K_GENERATED_OK\")\nendfunction()\ncmake_language(DEFER CALL _v2k)\n"
)
_run_cfg("${_s2k}" "${WORK}/case2k_bin" _rc2k _diag2k)
if(NOT _rc2k EQUAL 0
   OR NOT _diag2k MATCHES "CASE2K_GENERATED_OK"
   OR _diag2k MATCHES "\\[LibXR\\] Potential LTO flags detected"
)
  message(FATAL_ERROR "case2k failed on generated source:\n${_diag2k}")
endif()

# Case 2l: 源码目录已有同名文件时，add_custom_command(OUTPUT ...) 生成源码（含锚定构建目录的正则）仍须命中构建目录副本
set(_s2l "${WORK}/case2l_src")
file(MAKE_DIRECTORY "${_s2l}")
file(WRITE "${_s2l}/co_tasks.c" "int co_src(void) { return 0; }\n")
file(WRITE "${_s2l}/co_dir_tasks.c" "int co_dir_src(void) { return 0; }\n")
file(WRITE "${_s2l}/co_tmpl.c" "int co_gen(void) { return 0; }\n")
file(
  WRITE "${_s2l}/CMakeLists.txt"
  "cmake_minimum_required(VERSION 3.19)\nproject(coexist_gen_lto LANGUAGES C)\ninclude(\"${CHECK}\")\nadd_custom_command(OUTPUT co_tasks.c COMMAND \${CMAKE_COMMAND} -E copy \${CMAKE_CURRENT_SOURCE_DIR}/co_tmpl.c \${CMAKE_CURRENT_BINARY_DIR}/co_tasks.c)\nadd_custom_command(OUTPUT co_dir_tasks.c COMMAND \${CMAKE_COMMAND} -E copy \${CMAKE_CURRENT_SOURCE_DIR}/co_tmpl.c \${CMAKE_CURRENT_BINARY_DIR}/co_dir_tasks.c)\nadd_library(co_lib STATIC co_tasks.c co_dir_tasks.c)\ntarget_compile_options(co_lib PRIVATE -flto)\nxr_keep_sources_out_of_lto(\"(^|/)co_tasks\\\\.c$\" REQUIRED)\nxr_keep_sources_out_of_lto(\"(^|/)case2l_bin/co_dir_tasks\\\\.c$\" REQUIRED)\nfunction(_v2l)\n  foreach(_fn IN ITEMS co_tasks.c co_dir_tasks.c)\n    get_source_file_property(_o \"\${CMAKE_CURRENT_BINARY_DIR}/\${_fn}\" TARGET_DIRECTORY co_lib COMPILE_OPTIONS)\n    if(NOT \"-fno-lto\" IN_LIST _o)\n      message(FATAL_ERROR \"case2l missing -fno-lto on \${_fn}: \${_o}\")\n    endif()\n  endforeach()\n  message(STATUS \"CASE2L_COEXIST_OK\")\nendfunction()\ncmake_language(DEFER CALL _v2l)\n"
)
_run_cfg("${_s2l}" "${WORK}/case2l_bin" _rc2l _diag2l)
if(NOT _rc2l EQUAL 0
   OR NOT _diag2l MATCHES "CASE2L_COEXIST_OK"
   OR _diag2l MATCHES "\\[LibXR\\] Potential LTO flags detected"
)
  message(FATAL_ERROR "case2l failed on coexisting generated source:\n${_diag2l}")
endif()

# Case 2m: CMake 3.19 CMP0115 省略扩展名写法（相对/绝对/CMP0076 INTERFACE_SOURCES、.C/.ixx、OFF 单项及源码目录 .cpp 优先于构建目录无后缀文件）
set(_s2m "${WORK}/case2m_src")
file(MAKE_DIRECTORY "${_s2m}")
file(WRITE "${_s2m}/ext_tasks.c" "int ext_tasks(void) { return 0; }\n")
file(WRITE "${_s2m}/ext_abs.c" "int ext_abs(void) { return 0; }\n")
file(WRITE "${_s2m}/ext_iface_src.c" "int ext_iface_src(void) { return 0; }\n")
file(WRITE "${_s2m}/ext_prio.cpp" "int ext_prio(void) { return 1; }\n")
file(WRITE "${_s2m}/ext_prio.in" "int ext_prio_bin(void) { return 2; }\n")
file(WRITE "${_s2m}/upper_shim.C" "int upper_shim(void) { return 3; }\n")
file(WRITE "${_s2m}/OFF.c" "int off_fn(void) { return 4; }\n")
file(
  WRITE "${_s2m}/CMakeLists.txt"
  "cmake_minimum_required(VERSION 3.19)\nproject(cmp0115_ext_lto LANGUAGES C CXX)\ninclude(\"${CHECK}\")\nconfigure_file(ext_prio.in ext_prio COPYONLY)\nadd_library(ext_iface INTERFACE)\ntarget_sources(ext_iface INTERFACE ext_iface_src)\nadd_library(ext_lib STATIC ext_tasks \"\${CMAKE_CURRENT_SOURCE_DIR}/ext_abs\" ext_prio upper_shim)\ntarget_link_libraries(ext_lib PRIVATE ext_iface)\ntarget_compile_options(ext_lib PRIVATE -flto)\nadd_library(falsy_lib STATIC OFF)\ntarget_compile_options(falsy_lib PRIVATE -flto)\nxr_keep_sources_out_of_lto(\"(^|/)ext_(tasks|abs|iface_src)\\\\.c$\" REQUIRED)\nxr_keep_sources_out_of_lto(\"(^|/)ext_prio\\\\.cpp$\" REQUIRED)\nxr_keep_sources_out_of_lto(\"(^|/)upper_shim\\\\.c$\" REQUIRED)\nxr_keep_sources_out_of_lto(\"(^|/)off\\\\.c$\" REQUIRED)\nfunction(_v2m)\n  foreach(_fn IN ITEMS ext_tasks.c ext_abs.c ext_iface_src.c ext_prio.cpp upper_shim.C OFF.c)\n    get_source_file_property(_o \"\${CMAKE_CURRENT_SOURCE_DIR}/\${_fn}\" TARGET_DIRECTORY ext_lib COMPILE_OPTIONS)\n    if(NOT \"-fno-lto\" IN_LIST _o)\n      message(FATAL_ERROR \"case2m missing -fno-lto on \${_fn}: \${_o}\")\n    endif()\n  endforeach()\n  message(STATUS \"CASE2M_EXTENSIONLESS_OK\")\nendfunction()\ncmake_language(DEFER CALL _v2m)\n"
)
_run_cfg("${_s2m}" "${WORK}/case2m_bin" _rc2m _diag2m)
if(NOT _rc2m EQUAL 0
   OR NOT _diag2m MATCHES "CASE2M_EXTENSIONLESS_OK"
   OR _diag2m MATCHES "\\[LibXR\\] Potential LTO flags detected"
)
  message(FATAL_ERROR "case2m failed on extensionless source:\n${_diag2m}")
endif()

# Case 2n: configure_file 在构建目录生成的非命中源码不被前置属性查询污染且可正常构建
set(_s2n "${WORK}/case2n_src")
file(MAKE_DIRECTORY "${_s2n}")
file(WRITE "${_s2n}/cfg.c.in" "int cfg_fn(void) { return 7; }\n")
file(
  WRITE "${_s2n}/CMakeLists.txt"
  "cmake_minimum_required(VERSION 3.19)\nproject(unmatched_gen_cfg LANGUAGES C)\ninclude(\"${CHECK}\")\nconfigure_file(cfg.c.in config.c COPYONLY)\nadd_library(cfg_lib STATIC config.c)\nxr_keep_sources_out_of_lto(\"(^|/)other\\\\.c$\")\n"
)
_run_cfg("${_s2n}" "${WORK}/case2n_bin" _rc2n _diag2n)
if(NOT _rc2n EQUAL 0)
  message(
    FATAL_ERROR "case2n configure failed on unmatched generated config.c:\n${_diag2n}"
  )
endif()
execute_process(
  COMMAND "${CMAKE_COMMAND}" --build "${WORK}/case2n_bin" --target cfg_lib
  RESULT_VARIABLE _rc2n_build
  OUTPUT_VARIABLE _out2n_build
  ERROR_VARIABLE _err2n_build
)
if(NOT _rc2n_build EQUAL 0)
  message(
    FATAL_ERROR
      "case2n build failed on unmatched generated config.c:\n${_out2n_build}\n${_err2n_build}"
  )
endif()

# Case 2o: CMP0115=NEW（VERSION 3.20 / VERSION 3.19...3.20 / SET CMP0115 NEW 前后置 / PUSH-add_subdirectory-POP / if(FALSE) 死分支 / add_subdirectory 子工程）
if(NOT CMAKE_VERSION VERSION_LESS 3.20)
  foreach(
    _m2o IN
    ITEMS ver320
          range319_320
          pol_before
          pol_after_and_sub
          add_subdir_range
          push_sub_pop
          r12_edge_cases
  )
    set(_s2o "${WORK}/case2o_${_m2o}_src")
    set(_b2o "${WORK}/case2o_${_m2o}_bin")
    if(_m2o STREQUAL "r12_edge_cases")
      file(MAKE_DIRECTORY "${_s2o}/sub_early" "${_s2o}/sub_late" "${_s2o}/sub_nops"
           "${_s2o}/sub_edef" "${_s2o}/sub_cli_opt"
      )
      file(WRITE "${_s2o}/iso_new.cmake" "cmake_policy(SET CMP0115 NEW)\n")
      file(WRITE "${_s2o}/nops_new.cmake" "cmake_policy(SET CMP0115 NEW)\n")
      file(WRITE "${_s2o}/after_inc.c" "int after_inc(void) { return 1; }\n")
      file(WRITE "${_s2o}/sub_early/early_ext.c" "int early_ext(void) { return 2; }\n")
      file(WRITE "${_s2o}/sub_late/late_dup.c.cpp" "int late_cpp(void) { return 3; }\n")
      file(WRITE "${_s2o}/sub_late/late_tmpl.in" "int late_c(void) { return 4; }\n")
      file(WRITE "${_s2o}/sub_nops/nops_dup.c.cpp" "int nops_cpp(void) { return 5; }\n")
      file(WRITE "${_s2o}/sub_nops/nops_tmpl.in" "int nops_c(void) { return 6; }\n")
      file(WRITE "${_s2o}/sub_edef/edef_dup.c.cpp" "int edef_cpp(void) { return 7; }\n")
      file(WRITE "${_s2o}/sub_edef/edef_tmpl.in" "int edef_c(void) { return 8; }\n")
      file(WRITE "${_s2o}/sub_cli_opt/copt_dup.c.cpp"
           "int copt_cpp(void) { return 9; }\n"
      )
      file(WRITE "${_s2o}/sub_cli_opt/copt_tmpl.in" "int copt_c(void) { return 10; }\n")
      file(
        WRITE "${_s2o}/sub_early/CMakeLists.txt"
        "cmake_minimum_required(VERSION 3.19)\nif(PROJECT_USE_NEW)\n  cmake_policy(SET CMP0115 NEW)\nendif()\nadd_library(early_lib STATIC early_ext)\ntarget_compile_options(early_lib PRIVATE -flto)\n"
      )
      file(
        WRITE "${_s2o}/sub_late/CMakeLists.txt"
        "cmake_minimum_required(VERSION 3.19)\nconfigure_file(late_tmpl.in late_dup.c COPYONLY)\nadd_library(late_lib STATIC late_dup.c)\ntarget_compile_options(late_lib PRIVATE -flto)\n"
      )
      file(
        WRITE "${_s2o}/sub_nops/CMakeLists.txt"
        "cmake_minimum_required(VERSION 3.19)\ninclude(../nops_new.cmake NO_POLICY_SCOPE)\nconfigure_file(nops_tmpl.in nops_dup.c COPYONLY)\nadd_library(nops_lib STATIC nops_dup.c)\ntarget_compile_options(nops_lib PRIVATE -flto)\n"
      )
      file(
        WRITE "${_s2o}/sub_edef/CMakeLists.txt"
        "cmake_minimum_required(VERSION 3.19)\nset(flag \"\")\nset(unset_me \"x\")\nset(unset_me)\nif(DEFINED flag AND NOT DEFINED unset_me)\n  cmake_policy(SET CMP0115 NEW)\nendif()\nconfigure_file(edef_tmpl.in edef_dup.c COPYONLY)\nadd_library(edef_lib STATIC edef_dup.c)\ntarget_compile_options(edef_lib PRIVATE -flto)\n"
      )
      file(
        WRITE "${_s2o}/sub_cli_opt/CMakeLists.txt"
        "cmake_minimum_required(VERSION 3.19)\noption(USE_CLI_OPT \"\" OFF)\nset(USE_CLI_OPT OFF)\nunset(USE_CLI_OPT)\nif(USE_CLI_OPT)\n  cmake_policy(SET CMP0115 NEW)\nendif()\nconfigure_file(copt_tmpl.in copt_dup.c COPYONLY)\nadd_library(copt_lib STATIC copt_dup.c)\ntarget_compile_options(copt_lib PRIVATE -flto)\n"
      )
      file(
        WRITE "${_s2o}/CMakeLists.txt"
        "cmake_minimum_required(VERSION 3.19)\nproject(cmp0115_r12_edges LANGUAGES C CXX)\ninclude(\"${CHECK}\")\ninclude(iso_new.cmake)\ninclude(CMakePrintHelpers RESULT_VARIABLE _cmph_loaded)\nset(_zf \"0.0\")\nset(_zd \"00\")\nset(_semi \"a;b\")\nif(NOT _cmph_loaded OR NOT _zf OR NOT _zd OR NOT \"b\" IN_LIST _semi OR NOT (_semi STREQUAL \"a;b\" AND \"a;b\" STREQUAL _semi))\n  cmake_policy(SET CMP0115 NEW)\nendif()\nif(TRUE OR FALSE AND FALSE)\n  cmake_policy(SET CMP0115 NEW)\nendif()\nif(\"CACHE\")\n  cmake_policy(SET CMP0115 NEW)\nendif()\nadd_subdirectory(sub_early)\nset(CMAKE_POLICY_DEFAULT_CMP0115 NEW)\nadd_subdirectory(sub_late)\nunset(CMAKE_POLICY_DEFAULT_CMP0115)\nadd_subdirectory(sub_nops)\nadd_subdirectory(sub_edef)\nadd_subdirectory(sub_cli_opt)\nadd_library(root_old STATIC after_inc)\ntarget_compile_options(root_old PRIVATE -flto)\nset(PROJECT_USE_NEW ON)\nset(CMAKE_POLICY_DEFAULT_CMP0115 NEW CACHE STRING \"\" FORCE)\nxr_keep_sources_out_of_lto(\"(^|/)(after_inc|early_ext|late_dup|nops_dup|edef_dup|copt_dup)\\\\.c$\" REQUIRED)\nfunction(_v2o_r12)\n  get_source_file_property(_o1 \"\${CMAKE_CURRENT_SOURCE_DIR}/after_inc.c\" TARGET_DIRECTORY root_old COMPILE_OPTIONS)\n  get_source_file_property(_o2 \"\${CMAKE_CURRENT_SOURCE_DIR}/sub_early/early_ext.c\" TARGET_DIRECTORY early_lib COMPILE_OPTIONS)\n  get_source_file_property(_o3 \"\${CMAKE_CURRENT_BINARY_DIR}/sub_late/late_dup.c\" TARGET_DIRECTORY late_lib COMPILE_OPTIONS)\n  get_source_file_property(_o4 \"\${CMAKE_CURRENT_BINARY_DIR}/sub_nops/nops_dup.c\" TARGET_DIRECTORY nops_lib COMPILE_OPTIONS)\n  get_source_file_property(_o5 \"\${CMAKE_CURRENT_BINARY_DIR}/sub_edef/edef_dup.c\" TARGET_DIRECTORY edef_lib COMPILE_OPTIONS)\n  get_source_file_property(_o6 \"\${CMAKE_CURRENT_BINARY_DIR}/sub_cli_opt/copt_dup.c\" TARGET_DIRECTORY copt_lib COMPILE_OPTIONS)\n  foreach(_ov IN ITEMS _o1 _o2 _o3 _o4 _o5 _o6)\n    if(NOT \"-fno-lto\" IN_LIST \${_ov})\n      message(FATAL_ERROR \"case2o(r12_edge_cases) missing -fno-lto in \${_ov}: \${\${_ov}}\")\n    endif()\n  endforeach()\n  message(STATUS \"CASE2O_CMP0115_NEW_OK\")\nendfunction()\ncmake_language(DEFER CALL _v2o_r12)\n"
      )
      _run_cfg("${_s2o}" "${_b2o}" _rc2o _diag2o -DUSE_CLI_OPT:BOOL=ON)
      if(NOT _rc2o EQUAL 0
         OR NOT _diag2o MATCHES "CASE2O_CMP0115_NEW_OK"
         OR _diag2o MATCHES "\\[LibXR\\] Potential LTO flags detected"
      )
        message(FATAL_ERROR "case2o (r12_edge_cases) failed:\n${_diag2o}")
      endif()
      execute_process(
        COMMAND "${CMAKE_COMMAND}" --build "${_b2o}" --target root_old early_lib late_lib
                nops_lib edef_lib copt_lib
        RESULT_VARIABLE _rc2o_build
        OUTPUT_VARIABLE _out2o_build
        ERROR_VARIABLE _err2o_build
      )
      if(NOT _rc2o_build EQUAL 0)
        message(
          FATAL_ERROR
            "case2o (r12_edge_cases) build failed:\n${_out2o_build}\n${_err2o_build}"
        )
      endif()

      # 二次配置回归：已有 CMakeCache.txt 中 RECFG_NEW:BOOL=OFF，重配时后置 FORCE=ON 不得回流污染前置子目录
      set(_s2or "${WORK}/case2o_recfg_src")
      set(_b2or "${WORK}/case2o_recfg_bin")
      file(MAKE_DIRECTORY "${_s2or}/sub_pre" "${_s2or}/sub_post")
      file(WRITE "${_s2or}/sub_pre/pre_ext.c" "int pre_ext(void) { return 1; }\n")
      file(WRITE "${_s2or}/sub_post/post_dup.c.cpp" "int post_cpp(void) { return 2; }\n")
      file(WRITE "${_s2or}/sub_post/post_tmpl.in" "int post_c(void) { return 3; }\n")
      file(
        WRITE "${_s2or}/sub_pre/CMakeLists.txt"
        "cmake_minimum_required(VERSION 3.19)\nif(RECFG_NEW)\n  cmake_policy(SET CMP0115 NEW)\nendif()\nadd_library(pre_lib STATIC pre_ext)\ntarget_compile_options(pre_lib PRIVATE -flto)\n"
      )
      file(
        WRITE "${_s2or}/sub_post/CMakeLists.txt"
        "cmake_minimum_required(VERSION 3.19)\nif(RECFG_NEW)\n  cmake_policy(SET CMP0115 NEW)\nendif()\nconfigure_file(post_tmpl.in post_dup.c COPYONLY)\nadd_library(post_lib STATIC post_dup.c)\ntarget_compile_options(post_lib PRIVATE -flto)\n"
      )
      file(
        WRITE "${_s2or}/CMakeLists.txt"
        "cmake_minimum_required(VERSION 3.19)\nproject(cmp0115_recfg LANGUAGES C CXX)\ninclude(\"${CHECK}\")\noption(DO_FORCE_ON \"\" OFF)\noption(RECFG_NEW \"\" OFF)\nadd_subdirectory(sub_pre)\nif(DO_FORCE_ON)\n  set(RECFG_NEW ON CACHE BOOL \"\" FORCE)\n  add_subdirectory(sub_post)\nendif()\nxr_keep_sources_out_of_lto(\"(^|/)pre_ext\\\\.c$\" REQUIRED)\nif(DO_FORCE_ON)\n  xr_keep_sources_out_of_lto(\"(^|/)post_dup\\\\.c$\" REQUIRED)\nendif()\nfunction(_v2or)\n  get_source_file_property(_op \"\${CMAKE_CURRENT_SOURCE_DIR}/sub_pre/pre_ext.c\" TARGET_DIRECTORY pre_lib COMPILE_OPTIONS)\n  if(NOT \"-fno-lto\" IN_LIST _op)\n    message(FATAL_ERROR \"case2o(recfg) missing -fno-lto on pre_ext.c: \${_op}\")\n  endif()\n  if(DO_FORCE_ON)\n    get_source_file_property(_oq \"\${CMAKE_CURRENT_BINARY_DIR}/sub_post/post_dup.c\" TARGET_DIRECTORY post_lib COMPILE_OPTIONS)\n    if(NOT \"-fno-lto\" IN_LIST _oq)\n      message(FATAL_ERROR \"case2o(recfg) missing -fno-lto on post_dup.c: \${_oq}\")\n    endif()\n  endif()\n  message(STATUS \"CASE2O_RECFG_OK\")\nendfunction()\ncmake_language(DEFER CALL _v2or)\n"
      )
      _run_cfg("${_s2or}" "${_b2or}" _rc2or1 _diag2or1)
      if(NOT _rc2or1 EQUAL 0 OR NOT _diag2or1 MATCHES "CASE2O_RECFG_OK")
        message(FATAL_ERROR "case2o (recfg step 1) failed:\n${_diag2or1}")
      endif()
      _run_cfg("${_s2or}" "${_b2or}" _rc2or2 _diag2or2 -DDO_FORCE_ON:BOOL=ON)
      if(NOT _rc2or2 EQUAL 0
         OR NOT _diag2or2 MATCHES "CASE2O_RECFG_OK"
         OR _diag2or2 MATCHES "\\[LibXR\\] Potential LTO flags detected"
      )
        message(FATAL_ERROR "case2o (recfg step 2) failed:\n${_diag2or2}")
      endif()
      execute_process(
        COMMAND "${CMAKE_COMMAND}" --build "${_b2or}" --target pre_lib post_lib
        RESULT_VARIABLE _rc2or_b
        OUTPUT_VARIABLE _out2or_b
        ERROR_VARIABLE _err2or_b
      )
      if(NOT _rc2or_b EQUAL 0)
        message(FATAL_ERROR "case2o (recfg) build failed:\n${_out2or_b}\n${_err2or_b}")
      endif()
      continue()
    endif()
    file(MAKE_DIRECTORY "${_s2o}/sub")
    file(WRITE "${_s2o}/shim.c.in" "int shim_fn(void) { return 9; }\n")
    file(WRITE "${_s2o}/dup.c.cpp" "int dup_cpp(void) { return 1; }\n")
    file(WRITE "${_s2o}/dup_tmpl.in" "int dup_c(void) { return 2; }\n")
    file(WRITE "${_s2o}/sub/sub_dup.c.cpp" "int sub_dup_cpp(void) { return 3; }\n")
    file(WRITE "${_s2o}/sub/sub_tmpl.in" "int sub_dup_c(void) { return 4; }\n")
    file(
      WRITE "${_s2o}/sub/CMakeLists.txt"
      "if(FALSE)\n  cmake_policy(SET CMP0115 OLD)\nendif()\nconfigure_file(sub_tmpl.in sub_dup.c COPYONLY)\nadd_library(sub_shim STATIC sub_dup.c)\ntarget_compile_options(sub_shim PRIVATE -flto)\n"
    )
    if(_m2o STREQUAL "push_sub_pop")
      file(WRITE "${_s2o}/after_pop.c" "int after_pop(void) { return 5; }\n")
      file(
        WRITE "${_s2o}/CMakeLists.txt"
        "cmake_minimum_required(VERSION 3.19)\nproject(cmp0115_${_m2o} LANGUAGES C CXX)\ninclude(\"${CHECK}\")\nif(FALSE)\n  cmake_policy(SET CMP0115 NEW)\nendif()\ncmake_policy(PUSH)\ncmake_policy(SET CMP0115 NEW)\nadd_subdirectory(sub)\ncmake_policy(POP)\nadd_library(parent_old STATIC after_pop)\ntarget_compile_options(parent_old PRIVATE -flto)\nxr_keep_sources_out_of_lto(\"(^|/)sub_dup\\\\.c$\" REQUIRED)\nxr_keep_sources_out_of_lto(\"(^|/)after_pop\\\\.c$\" REQUIRED)\nfunction(_v2o_push)\n  get_source_file_property(_os \"\${CMAKE_CURRENT_BINARY_DIR}/sub/sub_dup.c\" TARGET_DIRECTORY sub_shim COMPILE_OPTIONS)\n  if(NOT \"-fno-lto\" IN_LIST _os)\n    message(FATAL_ERROR \"case2o(push_sub_pop) missing -fno-lto on sub/sub_dup.c: \${_os}\")\n  endif()\n  get_source_file_property(_op \"\${CMAKE_CURRENT_SOURCE_DIR}/after_pop.c\" TARGET_DIRECTORY parent_old COMPILE_OPTIONS)\n  if(NOT \"-fno-lto\" IN_LIST _op)\n    message(FATAL_ERROR \"case2o(push_sub_pop) missing -fno-lto on after_pop.c: \${_op}\")\n  endif()\n  message(STATUS \"CASE2O_CMP0115_NEW_OK\")\nendfunction()\ncmake_language(DEFER CALL _v2o_push)\n"
      )
      _run_cfg("${_s2o}" "${_b2o}" _rc2o _diag2o)
      if(NOT _rc2o EQUAL 0
         OR NOT _diag2o MATCHES "CASE2O_CMP0115_NEW_OK"
         OR _diag2o MATCHES "\\[LibXR\\] Potential LTO flags detected"
      )
        message(FATAL_ERROR "case2o (push_sub_pop) failed:\n${_diag2o}")
      endif()
      execute_process(
        COMMAND "${CMAKE_COMMAND}" --build "${_b2o}" --target sub_shim parent_old
        RESULT_VARIABLE _rc2o_build
        OUTPUT_VARIABLE _out2o_build
        ERROR_VARIABLE _err2o_build
      )
      if(NOT _rc2o_build EQUAL 0)
        message(
          FATAL_ERROR
            "case2o (push_sub_pop) build failed:\n${_out2o_build}\n${_err2o_build}"
        )
      endif()
      continue()
    endif()
    set(_reg2o "xr_keep_sources_out_of_lto(\"(^|/)(shim|dup|sub_dup)\\\\.c$\" REQUIRED)")
    if(_m2o STREQUAL "ver320")
      set(_hdr2o
          "cmake_minimum_required(VERSION 3.20)\nproject(cmp0115_${_m2o} LANGUAGES C CXX)\ninclude(\"${CHECK}\")"
      )
    elseif(_m2o STREQUAL "range319_320")
      set(_hdr2o
          "cmake_minimum_required(VERSION 3.19...3.20)\nproject(cmp0115_${_m2o} LANGUAGES C CXX)\ninclude(\"${CHECK}\")"
      )
    elseif(_m2o STREQUAL "pol_before")
      set(_hdr2o
          "cmake_minimum_required(VERSION 3.19)\ncmake_policy(SET CMP0115 NEW)\nproject(cmp0115_${_m2o} LANGUAGES C CXX)\ninclude(\"${CHECK}\")"
      )
    elseif(_m2o STREQUAL "pol_after_and_sub")
      set(_hdr2o
          "cmake_minimum_required(VERSION 3.19)\nproject(cmp0115_${_m2o} LANGUAGES C CXX)\ninclude(\"${CHECK}\")\ncmake_policy(SET CMP0115 NEW)"
      )
    else()
      file(MAKE_DIRECTORY "${_s2o}/mock_xr")
      file(WRITE "${_s2o}/mock_xr/CMakeLists.txt"
           "cmake_minimum_required(VERSION 3.19)\ninclude(\"${CHECK}\")\n${_reg2o}\n"
      )
      set(_hdr2o
          "cmake_minimum_required(VERSION 3.19...3.20)\nproject(cmp0115_${_m2o} LANGUAGES C CXX)\nadd_subdirectory(mock_xr)"
      )
      set(_reg2o "")
    endif()
    file(
      WRITE "${_s2o}/CMakeLists.txt"
      "${_hdr2o}\nconfigure_file(shim.c.in shim.c COPYONLY)\nconfigure_file(dup_tmpl.in dup.c COPYONLY)\nadd_library(shim STATIC shim.c dup.c)\ntarget_compile_options(shim PRIVATE -flto)\nadd_subdirectory(sub)\n${_reg2o}\nfunction(_v2o)\n  foreach(_fn IN ITEMS shim.c dup.c)\n    get_source_file_property(_o \"\${CMAKE_CURRENT_BINARY_DIR}/\${_fn}\" TARGET_DIRECTORY shim COMPILE_OPTIONS)\n    if(NOT \"-fno-lto\" IN_LIST _o)\n      message(FATAL_ERROR \"case2o(${_m2o}) missing -fno-lto on \${_fn}: \${_o}\")\n    endif()\n  endforeach()\n  get_source_file_property(_os \"\${CMAKE_CURRENT_BINARY_DIR}/sub/sub_dup.c\" TARGET_DIRECTORY sub_shim COMPILE_OPTIONS)\n  if(NOT \"-fno-lto\" IN_LIST _os)\n    message(FATAL_ERROR \"case2o(${_m2o}) missing -fno-lto on sub/sub_dup.c: \${_os}\")\n  endif()\n  message(STATUS \"CASE2O_CMP0115_NEW_OK\")\nendfunction()\ncmake_language(DEFER CALL _v2o)\n"
    )
    _run_cfg("${_s2o}" "${_b2o}" _rc2o _diag2o)
    if(NOT _rc2o EQUAL 0
       OR NOT _diag2o MATCHES "CASE2O_CMP0115_NEW_OK"
       OR _diag2o MATCHES "\\[LibXR\\] Potential LTO flags detected"
    )
      message(FATAL_ERROR "case2o (${_m2o}) failed under CMP0115=NEW:\n${_diag2o}")
    endif()
    execute_process(
      COMMAND "${CMAKE_COMMAND}" --build "${_b2o}" --target shim sub_shim
      RESULT_VARIABLE _rc2o_build
      OUTPUT_VARIABLE _out2o_build
      ERROR_VARIABLE _err2o_build
    )
    if(NOT _rc2o_build EQUAL 0)
      message(
        FATAL_ERROR
          "case2o (${_m2o}) build failed under CMP0115=NEW:\n${_out2o_build}\n${_err2o_build}"
      )
    endif()
  endforeach()
endif()

_run_cfg(
  "${_s2}"
  "${WORK}/case3_bin"
  _rc3
  _diag3
  -DENABLE_REQ=OFF
  -DENABLE_OPT=ON
  -DLIBXR_EXTRA_NO_LTO_SOURCES=no_such_file.c
)
if(_rc3 EQUAL 0 OR NOT _diag3 MATCHES
                   "\\[LibXR\\] LIBXR_EXTRA_NO_LTO_SOURCES does not exist:"
)
  message(
    FATAL_ERROR "case3: expected FATAL_ERROR for nonexistent extra source:\n${_diag3}"
  )
endif()

# Case 4: 真实 --wrap + -flto 回归（先探测 -O2 -flto 链接，支持时配置/构建/运行必须成功）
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
