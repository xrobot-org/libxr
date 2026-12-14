include(${CMAKE_CURRENT_LIST_DIR}/keep_out_of_lto.cmake)

# Detect system
# Preserve user-provided cache variables and normalize them only for internal use.
set(_xr_system "")
if(DEFINED LIBXR_SYSTEM AND NOT "${LIBXR_SYSTEM}" STREQUAL "")
  string(TOLOWER "${LIBXR_SYSTEM}" _xr_system)
  if(NOT "${LIBXR_SYSTEM}" STREQUAL "${_xr_system}")
    message(STATUS "Normalized LIBXR_SYSTEM: ${LIBXR_SYSTEM} -> ${_xr_system}")
  endif()
endif()

set(_xr_driver "")
if(DEFINED LIBXR_DRIVER AND NOT "${LIBXR_DRIVER}" STREQUAL "")
  string(TOLOWER "${LIBXR_DRIVER}" _xr_driver)
  if(NOT "${LIBXR_DRIVER}" STREQUAL "${_xr_driver}")
    message(STATUS "Normalized LIBXR_DRIVER: ${LIBXR_DRIVER} -> ${_xr_driver}")
  endif()
endif()

if(CMAKE_CROSSCOMPILING)
  message(STATUS "Cross compiling.")
elseif(NOT _xr_system)
  if(CMAKE_HOST_SYSTEM_NAME MATCHES "Linux")
    if(WEBOTS_HOME)
      set(_xr_system "webots")
      set(_xr_driver "webots")
    else()
      set(_xr_system "linux")
      set(_xr_driver "linux")
    endif()
  elseif(CMAKE_HOST_SYSTEM_NAME MATCHES "Windows")
    message(
      FATAL_ERROR
        "LibXR has no Windows system or driver layer. Set LIBXR_SYSTEM and "
        "LIBXR_DRIVER for the target platform with its cross toolchain file, or build "
        "the Linux host version under WSL or in ghcr.io/xrobot-org/docker-image-linux."
    )
  else()
    message(FATAL_ERROR "Unknown system.")
  endif()
endif()

if(NOT _xr_system)
  message(FATAL_ERROR "No system selected.")
endif()

# LIBXR_SINGLE_CORE 默认跟随目标系统：用户未显式设置时，每次配置都按当前 _xr_system 重新计算
# （linux/webots/windows 关闭，其余开启），作为普通变量不写入缓存，防止同一构建目录切换后端时
# 沿用上一次缓存；用 -DLIBXR_SINGLE_CORE=ON/OFF 显式设置后则保持用户的值。
# LIBXR_SINGLE_CORE defaults to the active system: when unset, recompute on every configure
# without writing to cache so switching backends in one build directory does not inherit
# stale cache; explicit -DLIBXR_SINGLE_CORE=ON/OFF overrides and remains cached.
if(NOT DEFINED LIBXR_SINGLE_CORE)
  if(_xr_system STREQUAL "linux"
     OR _xr_system STREQUAL "webots"
     OR _xr_system STREQUAL "windows"
  )
    set(LIBXR_SINGLE_CORE OFF)
  else()
    set(LIBXR_SINGLE_CORE ON)
  endif()
endif()

target_compile_definitions(${PROJECT_NAME} PUBLIC LIBXR_SYSTEM_${_xr_system}=True)

if(_xr_system STREQUAL "linux" OR _xr_system STREQUAL "webots")
  target_compile_definitions(${PROJECT_NAME} PUBLIC LIBXR_SYSTEM_POSIX_HOST=True)
endif()

if(_xr_driver)
  include(${CMAKE_CURRENT_LIST_DIR}/../driver/${_xr_driver}/CMakeLists.txt)
else()
  message(WARNING "No driver selected.")
endif()

include(${CMAKE_CURRENT_LIST_DIR}/../system/${_xr_system}/CMakeLists.txt)

message(STATUS "Platform: ${_xr_system}")

if(NOT DEFINED LIBXR_FASTCOPY_POLICY OR "${LIBXR_FASTCOPY_POLICY}" STREQUAL "")
  set(_xr_fastcopy_policy "SHIFTED_ODD")
else()
  string(TOUPPER "${LIBXR_FASTCOPY_POLICY}" _xr_fastcopy_policy)
endif()

if(NOT _xr_fastcopy_policy STREQUAL "SHIFTED_ODD" AND
   NOT _xr_fastcopy_policy STREQUAL "SHIFTED_ALL" AND
   NOT _xr_fastcopy_policy STREQUAL "STD_LIBC" AND
   NOT _xr_fastcopy_policy STREQUAL "UNALIGNED_WORD")
  message(
    FATAL_ERROR
      "Unsupported LIBXR_FASTCOPY_POLICY: ${LIBXR_FASTCOPY_POLICY} "
      "(expected SHIFTED_ODD, SHIFTED_ALL, STD_LIBC, or UNALIGNED_WORD)."
  )
endif()

foreach(_xr_mem_key FASTMOVE FASTSET FASTCMP)
  set(_xr_mem_var "LIBXR_${_xr_mem_key}_POLICY")
  if(NOT DEFINED ${_xr_mem_var} OR "${${_xr_mem_var}}" STREQUAL "")
    set(_xr_${_xr_mem_key}_policy "BUILTIN")
  else()
    string(TOUPPER "${${_xr_mem_var}}" _xr_${_xr_mem_key}_policy)
  endif()

  if(NOT _xr_${_xr_mem_key}_policy STREQUAL "BUILTIN" AND
     NOT _xr_${_xr_mem_key}_policy STREQUAL "STD_LIBC")
    message(
      FATAL_ERROR
        "Unsupported ${_xr_mem_var}: ${${_xr_mem_var}} "
        "(expected BUILTIN or STD_LIBC)."
    )
  endif()
endforeach()

message(
  STATUS
    "Memory policies: copy=${_xr_fastcopy_policy}, move=${_xr_FASTMOVE_policy}, "
    "set=${_xr_FASTSET_policy}, cmp=${_xr_FASTCMP_policy}"
)
target_compile_definitions(
  ${PROJECT_NAME}
  PRIVATE LIBXR_FASTCOPY_POLICY=LIBXR_FASTCOPY_POLICY_${_xr_fastcopy_policy}
          LIBXR_FASTMOVE_POLICY=LIBXR_MEM_POLICY_${_xr_FASTMOVE_policy}
          LIBXR_FASTSET_POLICY=LIBXR_MEM_POLICY_${_xr_FASTSET_policy}
          LIBXR_FASTCMP_POLICY=LIBXR_MEM_POLICY_${_xr_FASTCMP_policy}
)

if(NOT DEFINED LIBXR_DEFAULT_SCALAR)
  set(LIBXR_DEFAULT_SCALAR double)
endif()

if(NOT DEFINED LIBXR_LOG_LEVEL)
  set(LIBXR_LOG_LEVEL 4)
endif()

if(NOT DEFINED LIBXR_LOG_OUTPUT_LEVEL)
  set(LIBXR_LOG_OUTPUT_LEVEL 4)
endif()

if(NOT DEFINED XR_LOG_MESSAGE_MAX_LEN)
  set(XR_LOG_MESSAGE_MAX_LEN 64)
endif()

if(NOT DEFINED LIBXR_PRINT_ENABLE_INTEGER)
  set(LIBXR_PRINT_ENABLE_INTEGER 1)
endif()

if(NOT DEFINED LIBXR_PRINT_ENABLE_TEXT)
  set(LIBXR_PRINT_ENABLE_TEXT 1)
endif()

if(NOT DEFINED LIBXR_PRINT_ENABLE_POINTER)
  if(LIBXR_TEST_BUILD)
    set(LIBXR_PRINT_ENABLE_POINTER 1)
  else()
    set(LIBXR_PRINT_ENABLE_POINTER 0)
  endif()
endif()

if(NOT DEFINED LIBXR_PRINT_ENABLE_FLOAT)
  set(LIBXR_PRINT_ENABLE_FLOAT 1)
endif()

if(NOT DEFINED LIBXR_PRINT_INTEGER_ENABLE_BASE8_16)
  set(LIBXR_PRINT_INTEGER_ENABLE_BASE8_16 1)
endif()

if(NOT DEFINED LIBXR_PRINT_INTEGER_ENABLE_64BIT)
  if(LIBXR_TEST_BUILD)
    set(LIBXR_PRINT_INTEGER_ENABLE_64BIT 1)
  else()
    set(LIBXR_PRINT_INTEGER_ENABLE_64BIT 0)
  endif()
endif()

if(NOT DEFINED LIBXR_PRINT_FLOAT_ENABLE_FIXED)
  set(LIBXR_PRINT_FLOAT_ENABLE_FIXED 1)
endif()

if(NOT DEFINED LIBXR_PRINT_FLOAT_ENABLE_DOUBLE)
  if(LIBXR_TEST_BUILD)
    set(LIBXR_PRINT_FLOAT_ENABLE_DOUBLE 1)
  else()
    set(LIBXR_PRINT_FLOAT_ENABLE_DOUBLE 0)
  endif()
endif()

if(NOT DEFINED LIBXR_PRINT_FLOAT_ENABLE_SCIENTIFIC)
  if(LIBXR_TEST_BUILD)
    set(LIBXR_PRINT_FLOAT_ENABLE_SCIENTIFIC 1)
  else()
    set(LIBXR_PRINT_FLOAT_ENABLE_SCIENTIFIC 0)
  endif()
endif()

if(NOT DEFINED LIBXR_PRINT_FLOAT_ENABLE_GENERAL)
  if(LIBXR_TEST_BUILD)
    set(LIBXR_PRINT_FLOAT_ENABLE_GENERAL 1)
  else()
    set(LIBXR_PRINT_FLOAT_ENABLE_GENERAL 0)
  endif()
endif()

if(NOT DEFINED LIBXR_PRINT_FLOAT_ENABLE_LONG_DOUBLE)
  if(LIBXR_TEST_BUILD)
    set(LIBXR_PRINT_FLOAT_ENABLE_LONG_DOUBLE 1)
  else()
    set(LIBXR_PRINT_FLOAT_ENABLE_LONG_DOUBLE 0)
  endif()
endif()

if(NOT DEFINED LIBXR_PRINT_ENABLE_WIDTH)
  set(LIBXR_PRINT_ENABLE_WIDTH 1)
endif()

if(NOT DEFINED LIBXR_PRINT_ENABLE_PRECISION)
  set(LIBXR_PRINT_ENABLE_PRECISION 1)
endif()

if(NOT DEFINED LIBXR_PRINT_ENABLE_ALTERNATE)
  if(LIBXR_TEST_BUILD)
    set(LIBXR_PRINT_ENABLE_ALTERNATE 1)
  else()
    set(LIBXR_PRINT_ENABLE_ALTERNATE 0)
  endif()
endif()

if(NOT DEFINED LIBXR_PRINT_ENABLE_EXPLICIT_ARGUMENT_INDEXING)
  if(LIBXR_TEST_BUILD)
    set(LIBXR_PRINT_ENABLE_EXPLICIT_ARGUMENT_INDEXING 1)
  else()
    set(LIBXR_PRINT_ENABLE_EXPLICIT_ARGUMENT_INDEXING 0)
  endif()
endif()

set(_xr_print_compile_definitions
    LIBXR_PRINT_ENABLE_INTEGER=$<BOOL:${LIBXR_PRINT_ENABLE_INTEGER}>
    LIBXR_PRINT_ENABLE_TEXT=$<BOOL:${LIBXR_PRINT_ENABLE_TEXT}>
    LIBXR_PRINT_ENABLE_POINTER=$<BOOL:${LIBXR_PRINT_ENABLE_POINTER}>
    LIBXR_PRINT_ENABLE_FLOAT=$<BOOL:${LIBXR_PRINT_ENABLE_FLOAT}>
    LIBXR_PRINT_INTEGER_ENABLE_BASE8_16=$<BOOL:${LIBXR_PRINT_INTEGER_ENABLE_BASE8_16}>
    LIBXR_PRINT_INTEGER_ENABLE_64BIT=$<BOOL:${LIBXR_PRINT_INTEGER_ENABLE_64BIT}>
    LIBXR_PRINT_FLOAT_ENABLE_FIXED=$<BOOL:${LIBXR_PRINT_FLOAT_ENABLE_FIXED}>
    LIBXR_PRINT_FLOAT_ENABLE_DOUBLE=$<BOOL:${LIBXR_PRINT_FLOAT_ENABLE_DOUBLE}>
    LIBXR_PRINT_FLOAT_ENABLE_SCIENTIFIC=$<BOOL:${LIBXR_PRINT_FLOAT_ENABLE_SCIENTIFIC}>
    LIBXR_PRINT_FLOAT_ENABLE_GENERAL=$<BOOL:${LIBXR_PRINT_FLOAT_ENABLE_GENERAL}>
    LIBXR_PRINT_FLOAT_ENABLE_LONG_DOUBLE=$<BOOL:${LIBXR_PRINT_FLOAT_ENABLE_LONG_DOUBLE}>
    LIBXR_PRINT_ENABLE_WIDTH=$<BOOL:${LIBXR_PRINT_ENABLE_WIDTH}>
    LIBXR_PRINT_ENABLE_PRECISION=$<BOOL:${LIBXR_PRINT_ENABLE_PRECISION}>
    LIBXR_PRINT_ENABLE_ALTERNATE=$<BOOL:${LIBXR_PRINT_ENABLE_ALTERNATE}>
    LIBXR_PRINT_ENABLE_EXPLICIT_ARGUMENT_INDEXING=$<BOOL:${LIBXR_PRINT_ENABLE_EXPLICIT_ARGUMENT_INDEXING}>)

target_compile_definitions(
  ${PROJECT_NAME}
  PUBLIC LIBXR_DEFAULT_SCALAR=${LIBXR_DEFAULT_SCALAR}
  PUBLIC LIBXR_LOG_LEVEL=${LIBXR_LOG_LEVEL}
  PUBLIC LIBXR_LOG_OUTPUT_LEVEL=${LIBXR_LOG_OUTPUT_LEVEL}
  PUBLIC XR_LOG_MESSAGE_MAX_LEN=${XR_LOG_MESSAGE_MAX_LEN}
  PUBLIC ${_xr_print_compile_definitions})
