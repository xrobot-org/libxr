if(POLICY CMP0115 AND NOT CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  cmake_policy(GET CMP0115 _xr_parent_cmp0115)
  get_directory_property(_xr_parent_dir PARENT_DIRECTORY)
  if(_xr_parent_dir)
    set_property(
      DIRECTORY "${_xr_parent_dir}" PROPERTY XR_DIR_CMP0115 "${_xr_parent_cmp0115}"
    )
  endif()
  unset(_xr_parent_cmp0115)
  unset(_xr_parent_dir)
endif()
cmake_minimum_required(VERSION 3.19)

project(xr LANGUAGES C CXX ASM)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

option(LIBXR_DEV_ASSERT_BUILD "Enable LibXR maintainer-only development assertions" OFF)

# LIBXR_DEBUG_BUILD 默认跟随构建类型：用户未显式设置时，单配置生成器按当前 CMAKE_BUILD_TYPE
# 重新计算（Debug 开启、其余关闭），多配置生成器通过生成器表达式跟随 $<CONFIG:Debug>，均不写入
# 缓存；用 -DLIBXR_DEBUG_BUILD=ON/OFF 显式设置后该值进入缓存，此后始终按用户的值。它与维护者专用
# 的 LIBXR_DEV_ASSERT_BUILD 相互独立。
# LIBXR_DEBUG_BUILD defaults to the build type: when unset, single-config generators
# recompute it from CMAKE_BUILD_TYPE on every configure and multi-config generators follow
# $<CONFIG:Debug> without writing to cache; explicit -DLIBXR_DEBUG_BUILD=ON/OFF stays
# cached and always wins. It is independent of the maintainer-only LIBXR_DEV_ASSERT_BUILD.
get_property(_xr_is_multi_config GLOBAL PROPERTY GENERATOR_IS_MULTI_CONFIG)
set(_xr_debug_build_genex OFF)
if(NOT DEFINED LIBXR_DEBUG_BUILD)
  if(_xr_is_multi_config)
    set(_xr_debug_build_genex ON)
  elseif(CMAKE_BUILD_TYPE STREQUAL "Debug")
    set(LIBXR_DEBUG_BUILD ON)
  else()
    set(LIBXR_DEBUG_BUILD OFF)
  endif()
endif()

if(LIBXR_SHARED_BUILD)
  add_library(${PROJECT_NAME} SHARED)
elseif(LIBXR_STATIC_BUILD)
  add_library(${PROJECT_NAME} STATIC)
elseif(LIBXR_OBJECT_BUILD)
  add_library(${PROJECT_NAME} OBJECT)
else()
  add_library(${PROJECT_NAME} STATIC)
endif()

# 需要 C++20。编译器特性探测被跳过时（HPM SDK 的 find_package 强制指定编译器，探测结果
# 拿不到），直接加 C++20 编译选项，工程因此不必再恢复探测。选项按 CMAKE_CXX_EXTENSIONS
# 选择，与探测路径得到的 -std=gnu++20 一致；该变量默认开启，强制编译器下探测不给它赋值，
# 未定义时按默认（开启）处理。
# C++20 is required. When the compiler feature detection was skipped (HPM SDK's
# find_package forces the compiler, so the detection results are unavailable), the C++20
# option is added directly and projects do not have to restore the detection. The option
# follows CMAKE_CXX_EXTENSIONS, matching the -std=gnu++20 that the detection path produces;
# the variable is on by default and stays unset under a forced compiler, where the default
# (on) applies.
if("cxx_std_20" IN_LIST CMAKE_CXX_COMPILE_FEATURES)
  target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_20)
elseif(MSVC)
  target_compile_options(${PROJECT_NAME} PUBLIC $<$<COMPILE_LANGUAGE:CXX>:/std:c++20>)
elseif(DEFINED CMAKE_CXX_EXTENSIONS AND NOT CMAKE_CXX_EXTENSIONS)
  target_compile_options(${PROJECT_NAME} PUBLIC $<$<COMPILE_LANGUAGE:CXX>:-std=c++20>)
else()
  target_compile_options(${PROJECT_NAME} PUBLIC $<$<COMPILE_LANGUAGE:CXX>:-std=gnu++20>)
endif()

target_compile_options(
  ${PROJECT_NAME}
  PUBLIC -Wno-psabi
  PUBLIC -fmacro-prefix-map=${CMAKE_SOURCE_DIR}=.
)

include(cmake/config.cmake)

if(_xr_debug_build_genex)
  target_compile_definitions(${PROJECT_NAME} PUBLIC $<$<CONFIG:Debug>:LIBXR_DEBUG_BUILD>)
elseif(LIBXR_DEBUG_BUILD)
  target_compile_definitions(${PROJECT_NAME} PUBLIC LIBXR_DEBUG_BUILD)
endif()

if(LIBXR_DEV_ASSERT_BUILD)
  target_compile_definitions(${PROJECT_NAME} PUBLIC LIBXR_DEV_ASSERT_BUILD)
endif()

target_compile_definitions(
  ${PROJECT_NAME} PUBLIC LIBXR_SINGLE_CORE=$<BOOL:${LIBXR_SINGLE_CORE}>
)

set(${PROJECT_NAME}_CORE_SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/src/core/libxr_mem_cmp.cpp"
                                 "${CMAKE_CURRENT_SOURCE_DIR}/src/core/libxr_mem_o3.cpp"
)

set(${PROJECT_NAME}_SYSTEM_SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/src/system/timer.cpp")

set(${PROJECT_NAME}_DRIVER_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/src/driver/bus.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/driver/can.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/driver/driver_async_condition.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/driver/flash.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/driver/i2c.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/driver/power.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/driver/spi.cpp"
)

set(${PROJECT_NAME}_UTILS_SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/src/utils/crc_o3.cpp")

set(${PROJECT_NAME}_STRUCTURE_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/src/structure/double_buffer.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/structure/lockfree_list.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/structure/slot_pool.cpp"
)

set(${PROJECT_NAME}_STRUCTURE_SUBDIR_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/src/structure/queue/spsc_queue_base.cpp"
)

set(${PROJECT_NAME}_MIDDLEWARE_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/src/middleware/event.cpp"
)

set(${PROJECT_NAME}_MIDDLEWARE_SUBDIR_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/src/middleware/database/raw_sequential.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/middleware/logger/logger.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/middleware/message/publish.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/middleware/message/topic.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/middleware/ramfs/ramfs.cpp"
)

set(${PROJECT_NAME}_MIDDLEWARE_NESTED_SUBDIR_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/src/middleware/message/packet/packet.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/middleware/message/server/server.cpp"
)

target_sources(
  ${PROJECT_NAME}
  PRIVATE ${${PROJECT_NAME}_CORE_SOURCES}
  PRIVATE ${${PROJECT_NAME}_SYSTEM_SOURCES}
  PRIVATE ${${PROJECT_NAME}_DRIVER_SOURCES}
  PRIVATE ${${PROJECT_NAME}_SYSTEM_EXT_SOURCES}
  PRIVATE ${${PROJECT_NAME}_UTILS_SOURCES}
  PRIVATE ${${PROJECT_NAME}_STRUCTURE_SOURCES}
  PRIVATE ${${PROJECT_NAME}_STRUCTURE_SUBDIR_SOURCES}
  PRIVATE ${${PROJECT_NAME}_MIDDLEWARE_SOURCES}
  PRIVATE ${${PROJECT_NAME}_MIDDLEWARE_SUBDIR_SOURCES}
  PRIVATE ${${PROJECT_NAME}_MIDDLEWARE_NESTED_SUBDIR_SOURCES}
)

set(_xr_force_o3_sources "${CMAKE_CURRENT_SOURCE_DIR}/src/core/libxr_mem_o3.cpp"
                         "${CMAKE_CURRENT_SOURCE_DIR}/src/utils/crc_o3.cpp"
)

if(_xr_force_o3_sources)
  if(CMAKE_CXX_COMPILER_ID STREQUAL "MSVC")
    set_property(
      SOURCE ${_xr_force_o3_sources}
      APPEND
      PROPERTY COMPILE_OPTIONS "/O2"
    )
  elseif(
    CMAKE_CXX_COMPILER_ID STREQUAL "GNU"
    OR CMAKE_CXX_COMPILER_ID STREQUAL "Clang"
    OR CMAKE_CXX_COMPILER_ID STREQUAL "AppleClang"
  )
    set_property(
      SOURCE ${_xr_force_o3_sources}
      APPEND
      PROPERTY COMPILE_OPTIONS "-O3"
    )
  else()
    message(WARNING "LibXR file-level optimized sources are not configured for compiler: "
                    "${CMAKE_CXX_COMPILER_ID}"
    )
  endif()
endif()

# 底层内存函数对任意类型缓冲区做字宽别名访问；禁用严格别名以防 LTO 跨 TU 内联误优化。
# Low-level memory routines alias arbitrary buffers as words; disable strict
# aliasing so LTO cross-TU inlining cannot misoptimize caller loads/stores.
if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU"
   OR CMAKE_CXX_COMPILER_ID STREQUAL "Clang"
   OR CMAKE_CXX_COMPILER_ID STREQUAL "AppleClang"
)
  set_property(
    SOURCE "${CMAKE_CURRENT_SOURCE_DIR}/src/core/libxr_mem_o3.cpp"
           "${CMAKE_CURRENT_SOURCE_DIR}/src/core/libxr_mem_cmp.cpp"
    APPEND
    PROPERTY COMPILE_OPTIONS "-fno-strict-aliasing"
  )
endif()

include(${CMAKE_CURRENT_SOURCE_DIR}/src/core/CMakeLists.txt)

# The current tree still relies on basename and short subtree includes across major layers.
# Keep the exported roots explicit here until the include-style migration lands.
set(_xr_public_include_dirs
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${CMAKE_CURRENT_SOURCE_DIR}/src/core
    ${CMAKE_CURRENT_SOURCE_DIR}/src/system
    ${CMAKE_CURRENT_SOURCE_DIR}/src/utils
    ${CMAKE_CURRENT_SOURCE_DIR}/src/structure
    ${CMAKE_CURRENT_SOURCE_DIR}/src/middleware
    ${CMAKE_CURRENT_SOURCE_DIR}/src/driver
    ${CMAKE_CURRENT_SOURCE_DIR}/system/${_xr_system}
    ${CMAKE_CURRENT_SOURCE_DIR}/src/core/assert
    ${CMAKE_CURRENT_SOURCE_DIR}/src/core/print
    ${CMAKE_CURRENT_SOURCE_DIR}/src/core/rw
    ${CMAKE_CURRENT_SOURCE_DIR}/src/structure/queue
    ${CMAKE_CURRENT_SOURCE_DIR}/src/middleware/database
    ${CMAKE_CURRENT_SOURCE_DIR}/src/middleware/logger
    ${CMAKE_CURRENT_SOURCE_DIR}/src/middleware/message
    ${CMAKE_CURRENT_SOURCE_DIR}/src/middleware/ramfs
    ${CMAKE_CURRENT_SOURCE_DIR}/src/middleware/terminal
)

target_include_directories(${PROJECT_NAME} PUBLIC ${_xr_public_include_dirs})

if(_xr_driver)
  target_include_directories(
    ${PROJECT_NAME} PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/driver/${_xr_driver}
  )
endif()

# XRUSB
if(_xr_driver)
  include(${CMAKE_CURRENT_SOURCE_DIR}/src/driver/usb/CMakeLists.txt)
endif()

if(_xr_system MATCHES "webots")
  target_link_directories(${PROJECT_NAME} PUBLIC ${WEBOTS_HOME}/lib/controller)

  target_link_libraries(
    ${PROJECT_NAME}
    PUBLIC ${LIBRARIES}
    PUBLIC ${CMAKE_SHARED_LIBRARY_PREFIX}Controller${CMAKE_SHARED_LIBRARY_SUFFIX}
    PUBLIC ${CMAKE_SHARED_LIBRARY_PREFIX}CppController${CMAKE_SHARED_LIBRARY_SUFFIX}
  )

  target_include_directories(
    ${PROJECT_NAME}
    PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}
    PUBLIC ${WEBOTS_HOME}/include/controller/c
    PUBLIC ${WEBOTS_HOME}/include/controller/cpp
    PUBLIC ${WEBOTS_HOME}/lib/controller
  )
endif()

add_subdirectory(lib/Eigen)

target_include_directories(${PROJECT_NAME} PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/lib/Eigen)

target_compile_definitions(${PROJECT_NAME} PUBLIC EIGEN_NO_IO)

# XRobot integration. A BSP enables it by setting XROBOT_MODULES_DIR to <BSP root>/Modules.
include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/XRobot.cmake)

# Register any user-supplied LIBXR_EXTRA_NO_LTO_SOURCES even on drivers without built-in
# xr_keep_sources_out_of_lto calls or when set after add_subdirectory(libxr).
_xr_ensure_no_lto_deferred()

if(LIBXR_TEST_BUILD)
  if(NOT LIBXR_SHARED_BUILD AND CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    set_property(
      SOURCE "${CMAKE_CURRENT_SOURCE_DIR}/src/core/assert/fatal_error.cpp"
      APPEND
      PROPERTY COMPILE_OPTIONS "-fno-lto"
    )
  endif()
  enable_testing()
  add_subdirectory(test)
endif()
