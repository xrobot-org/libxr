# 校验并初始化 CMake 测试脚本使用的临时 WORK 目录，防止误删仓库或已有外部非空目录。
# Validate and prepare a dedicated WORK directory for CMake test scripts.

function(xr_prepare_cmake_test_work_dir work_path repo_dir)
  if("${work_path}" STREQUAL "")
    message(FATAL_ERROR "WORK must be set to a dedicated scratch directory.")
  endif()
  file(REAL_PATH "${repo_dir}" _repo_real)
  get_filename_component(_work_cur "${work_path}" ABSOLUTE)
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
  if("${_work_abs}" MATCHES "\\["
     OR "${_work_abs}" MATCHES "\\]"
     OR "${_work_abs}" MATCHES "\\*"
     OR "${_work_abs}" MATCHES "\\?"
  )
    message(FATAL_ERROR "Refusing WORK path with glob metacharacters: ${_work_abs}")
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
  if(EXISTS "${_work_abs}")
    if(NOT IS_DIRECTORY "${_work_abs}")
      message(FATAL_ERROR "Refusing non-directory WORK path: ${_work_abs}")
    endif()
    file(
      GLOB _work_entries
      LIST_DIRECTORIES TRUE
      "${_work_abs}/*" "${_work_abs}/.*"
    )
    list(FILTER _work_entries EXCLUDE REGEX "/\\.\\.?$")
    if(NOT "${_work_entries}" STREQUAL "" AND NOT EXISTS
                                              "${_work_abs}/.libxr_cmake_test_work"
    )
      message(
        FATAL_ERROR
          "Refusing non-empty WORK directory without .libxr_cmake_test_work marker: ${_work_abs}"
      )
    endif()
  endif()
  file(REMOVE_RECURSE "${_work_abs}")
  file(MAKE_DIRECTORY "${_work_abs}")
  file(WRITE "${_work_abs}/.libxr_cmake_test_work" "libxr-cmake-test\n")
endfunction()
