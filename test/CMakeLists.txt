if(NOT _xr_system STREQUAL "linux")
  message(FATAL_ERROR "Automatic tests require LIBXR_SYSTEM=linux.")
endif()

set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}")

if(LIBXR_SHARED_BUILD)
  target_link_options(xr PRIVATE -Wl,-Bno-symbolic)
endif()

function(xr_configure_fatal_hook target)
  target_sources(${target} PRIVATE support/fatal_hook.cpp)
  if(LIBXR_SHARED_BUILD)
    target_compile_definitions(${target} PRIVATE LIBXR_TEST_FATAL_HOOK_SHARED)
    target_link_libraries(${target} PRIVATE ${CMAKE_DL_LIBS})
    set_target_properties(${target} PROPERTIES ENABLE_EXPORTS ON)
  else()
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
      set_property(
        SOURCE support/fatal_hook.cpp
        APPEND
        PROPERTY COMPILE_OPTIONS "-fno-lto"
      )
    endif()
    target_link_options(
      ${target} PRIVATE -Wl,--wrap=libxr_fatal_error
      -Wl,--wrap=libxr_fatal_error_and_print
    )
  endif()
endfunction()

function(xr_add_test_binary target)
  add_executable(${target} ${ARGN})
  target_link_libraries(${target} PRIVATE xr)
  target_include_directories(
    ${target} PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}" "${CMAKE_CURRENT_SOURCE_DIR}/support"
  )
endfunction()

function(xr_add_direct_case_tests binary)
  foreach(case IN LISTS ARGN)
    add_test(NAME ${case} COMMAND ${binary} --direct-case ${case})
    set_tests_properties(${case} PROPERTIES TIMEOUT 60)
  endforeach()
endfunction()

# ---- 编译期断言与配置矩阵检查 / Compile-time assertion and config probes ----

add_library(
  test_assert_disabled OBJECT
  config/assert_disabled_headers.cpp ../src/core/rw/async_request.cpp
  ../src/core/rw/make_sync.cpp ../src/core/rw/read_port.cpp ../src/core/rw/write_port.cpp
)
target_include_directories(
  test_assert_disabled PRIVATE $<TARGET_PROPERTY:xr,INTERFACE_INCLUDE_DIRECTORIES>
)
target_compile_definitions(
  test_assert_disabled PRIVATE $<TARGET_PROPERTY:xr,INTERFACE_COMPILE_DEFINITIONS>
)
target_compile_options(
  test_assert_disabled PRIVATE -ULIBXR_DEBUG_BUILD -ULIBXR_DEV_ASSERT_BUILD -Wall -Werror
                               -Wunused-parameter
)

foreach(debug RANGE 0 1)
  foreach(dev RANGE 0 1)
    set(mode_target test_assert_${debug}_${dev})
    add_executable(${mode_target} config/assert_modes.cpp)
    target_include_directories(${mode_target} PRIVATE . ../src/core)
    if(debug)
      target_compile_definitions(${mode_target} PRIVATE LIBXR_DEBUG_BUILD)
    endif()
    if(dev)
      target_compile_definitions(${mode_target} PRIVATE LIBXR_DEV_ASSERT_BUILD)
    endif()
    add_test(NAME ${mode_target} COMMAND ${mode_target})
    set_tests_properties(${mode_target} PROPERTIES TIMEOUT 10)
  endforeach()
endforeach()

add_library(
  test_print_config_matrix OBJECT
  config/test_float_disabled.cpp
  config/test_float_fixed_only.cpp
  config/test_float_precision_limit.cpp
  config/test_integer_base_disabled.cpp
  config/test_integer_text_disabled.cpp
  config/test_pointer_64bit_disabled.cpp
  config/test_syntax_switches_disabled.cpp
)
add_dependencies(test_print_config_matrix xr)
target_compile_features(test_print_config_matrix PRIVATE cxx_std_20)
target_compile_definitions(
  test_print_config_matrix PRIVATE $<TARGET_PROPERTY:xr,INTERFACE_COMPILE_DEFINITIONS>
)
target_include_directories(
  test_print_config_matrix
  PRIVATE config $<TARGET_PROPERTY:xr,INTERFACE_INCLUDE_DIRECTORIES>
          "${CMAKE_CURRENT_SOURCE_DIR}/../lib/Eigen"
)

# ---- Memory::Fast* 策略矩阵 / Memory::Fast* policy matrix ----

include(CheckCXXSourceCompiles)

string(
  CONCAT _xr_unaligned_probe_src
         "#if defined(__ARM_FEATURE_UNALIGNED) || defined(__x86_64__) || "
         "defined(__i386__) || defined(_M_X64) || defined(_M_IX86) || "
         "defined(__aarch64__) || defined(_M_ARM64) || "
         "defined(__riscv_misaligned_fast)\n"
         "int main() { return 0; }\n"
         "#else\n"
         "#error no_fast_unaligned_word\n"
         "#endif\n"
)
check_cxx_source_compiles("${_xr_unaligned_probe_src}" _xr_has_fast_unaligned_word)

if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU"
   OR CMAKE_CXX_COMPILER_ID STREQUAL "Clang"
   OR CMAKE_CXX_COMPILER_ID STREQUAL "AppleClang"
)
  set_property(
    SOURCE ../src/core/libxr_mem_o3.cpp ../src/core/libxr_mem_cmp.cpp
    APPEND
    PROPERTY COMPILE_OPTIONS "-fno-strict-aliasing"
  )

  set(_xr_saved_required_flags "${CMAKE_REQUIRED_FLAGS}")
  set(_xr_saved_required_link_options "${CMAKE_REQUIRED_LINK_OPTIONS}")
  set(CMAKE_REQUIRED_FLAGS "-O3 -flto")
  set(CMAKE_REQUIRED_LINK_OPTIONS "-O3" "-flto")
  check_cxx_source_compiles("int main() { return 0; }" _xr_mem_supports_lto)
  set(CMAKE_REQUIRED_FLAGS "${_xr_saved_required_flags}")
  set(CMAKE_REQUIRED_LINK_OPTIONS "${_xr_saved_required_link_options}")
else()
  set(_xr_mem_supports_lto FALSE)
endif()

function(
  xr_add_mem_policy_test
  name
  copy_policy
  move_policy
  set_policy
  cmp_policy
  word_size
)
  cmake_parse_arguments(_MEM "LTO" "" "" ${ARGN})
  set(_target "test_mem_policy_${name}")
  add_executable(
    ${_target} config/test_mem_policy.cpp ../src/core/libxr_mem_o3.cpp
               ../src/core/libxr_mem_cmp.cpp
  )
  target_include_directories(${_target} PRIVATE . ../src/core)
  target_compile_features(${_target} PRIVATE cxx_std_20)
  target_compile_definitions(
    ${_target}
    PRIVATE LIBXR_FASTCOPY_POLICY=${copy_policy} LIBXR_FASTMOVE_POLICY=${move_policy}
            LIBXR_FASTSET_POLICY=${set_policy} LIBXR_FASTCMP_POLICY=${cmp_policy}
  )
  if(NOT "${word_size}" STREQUAL "DEFAULT")
    target_compile_definitions(${_target} PRIVATE LIBXR_MEM_WORD_SIZE=${word_size})
  endif()
  if(_MEM_LTO)
    target_compile_options(${_target} PRIVATE -O3 -flto -Wall -Wextra -Werror)
    target_link_options(${_target} PRIVATE -O3 -flto)
  else()
    target_compile_options(${_target} PRIVATE -O3 -Wall -Wextra -Werror)
  endif()
  add_test(NAME ${_target} COMMAND ${_target})
  set_tests_properties(${_target} PROPERTIES TIMEOUT 10)
endfunction()

xr_add_mem_policy_test(
  std_libc LIBXR_FASTCOPY_POLICY_STD_LIBC LIBXR_MEM_POLICY_STD_LIBC
  LIBXR_MEM_POLICY_STD_LIBC LIBXR_MEM_POLICY_STD_LIBC DEFAULT
)
xr_add_mem_policy_test(
  mixed_esp_xtensa LIBXR_FASTCOPY_POLICY_STD_LIBC LIBXR_MEM_POLICY_BUILTIN
  LIBXR_MEM_POLICY_STD_LIBC LIBXR_MEM_POLICY_BUILTIN 4U
)
xr_add_mem_policy_test(
  shifted_odd_32 LIBXR_FASTCOPY_POLICY_SHIFTED_ODD LIBXR_MEM_POLICY_BUILTIN
  LIBXR_MEM_POLICY_BUILTIN LIBXR_MEM_POLICY_BUILTIN 4U
)
xr_add_mem_policy_test(
  shifted_odd_64 LIBXR_FASTCOPY_POLICY_SHIFTED_ODD LIBXR_MEM_POLICY_BUILTIN
  LIBXR_MEM_POLICY_BUILTIN LIBXR_MEM_POLICY_BUILTIN 8U
)
if(_xr_has_fast_unaligned_word)
  xr_add_mem_policy_test(
    unaligned_word LIBXR_FASTCOPY_POLICY_UNALIGNED_WORD LIBXR_MEM_POLICY_BUILTIN
    LIBXR_MEM_POLICY_BUILTIN LIBXR_MEM_POLICY_BUILTIN DEFAULT
  )
endif()

xr_add_mem_policy_test(
  shifted_all_32 LIBXR_FASTCOPY_POLICY_SHIFTED_ALL LIBXR_MEM_POLICY_BUILTIN
  LIBXR_MEM_POLICY_BUILTIN LIBXR_MEM_POLICY_BUILTIN 4U
)
xr_add_mem_policy_test(
  shifted_all_64 LIBXR_FASTCOPY_POLICY_SHIFTED_ALL LIBXR_MEM_POLICY_BUILTIN
  LIBXR_MEM_POLICY_BUILTIN LIBXR_MEM_POLICY_BUILTIN 8U
)
if(_xr_mem_supports_lto)
  xr_add_mem_policy_test(
    lto_32
    LIBXR_FASTCOPY_POLICY_SHIFTED_ODD
    LIBXR_MEM_POLICY_BUILTIN
    LIBXR_MEM_POLICY_BUILTIN
    LIBXR_MEM_POLICY_BUILTIN
    4U
    LTO
  )
  xr_add_mem_policy_test(
    lto_64
    LIBXR_FASTCOPY_POLICY_SHIFTED_ODD
    LIBXR_MEM_POLICY_BUILTIN
    LIBXR_MEM_POLICY_BUILTIN
    LIBXR_MEM_POLICY_BUILTIN
    8U
    LTO
  )
endif()

# ---- 独立链接 / 独立运行目标 / Standalone link & runtime targets ----

# 裸机 Semaphore 原子计数与空闲定时刷新验证，不链接 Linux xr 库。
# Bare-metal Semaphore atomic_ref counting and idle timer refresh; standalone link.
add_executable(
  test_none_semaphore
  system/test_none_semaphore.cpp ../src/system/timer.cpp
  ../src/structure/lockfree_list.cpp ../system/none/libxr_system.cpp
  ../system/none/semaphore.cpp ../system/none/thread.cpp
)
target_include_directories(
  test_none_semaphore PRIVATE . ../system/none
                              $<TARGET_PROPERTY:xr,INTERFACE_INCLUDE_DIRECTORIES>
)
get_target_property(_xr_none_sem_test_definitions xr INTERFACE_COMPILE_DEFINITIONS)
list(FILTER _xr_none_sem_test_definitions EXCLUDE REGEX
     "^LIBXR_SYSTEM_|^LIBXR_SINGLE_CORE="
)
target_compile_definitions(
  test_none_semaphore PRIVATE ${_xr_none_sem_test_definitions}
                              LIBXR_NOT_SUPPORT_MUTI_THREAD=1 LIBXR_SINGLE_CORE=1
)
target_compile_features(test_none_semaphore PRIVATE cxx_std_20)
find_package(Threads REQUIRED)
target_link_libraries(test_none_semaphore PRIVATE Threads::Threads)
add_test(NAME test_none_semaphore COMMAND test_none_semaphore)
set_tests_properties(test_none_semaphore PROPERTIES TIMEOUT 10)

# 可控时钟 DFU 运行时防 ABA 与弱内存序验证；不链接 Linux xr 库。
# Controlled-clock DFU runtime ABA prevention and weak-memory test; standalone link.
add_executable(
  test_dfu_runtime_aba
  usb/test_dfu_runtime_aba.cpp
  ../src/core/libxr_mem_o3.cpp
  ../src/driver/usb/core/ep.cpp
  ../src/driver/usb/core/ep_single.cpp
  ../src/driver/usb/core/ep_pool.cpp
  ../src/driver/usb/core/ep_slots.cpp
  ../src/driver/usb/core/usb_service.cpp
  ../src/driver/usb/device/device_class.cpp
  ../src/driver/usb/device/bos/winusb_msos20_feature.cpp
  ../src/driver/usb/device/dfu/dfu_def.cpp
  ../src/driver/usb/device/dfu/dfu_runtime.cpp
)
target_include_directories(
  test_dfu_runtime_aba
  PRIVATE . ../src/driver/usb/core ../src/driver/usb/device ../src/driver/usb/device/bos
          ../src/driver/usb/device/dfu
          $<TARGET_PROPERTY:xr,INTERFACE_INCLUDE_DIRECTORIES>
)
target_compile_definitions(
  test_dfu_runtime_aba PRIVATE $<TARGET_PROPERTY:xr,INTERFACE_COMPILE_DEFINITIONS>
)
target_compile_features(test_dfu_runtime_aba PRIVATE cxx_std_20)
add_test(NAME test_dfu_runtime_aba COMMAND test_dfu_runtime_aba)
set_tests_properties(test_dfu_runtime_aba PROPERTIES TIMEOUT 10)

# 独立单 TU EKF 功能与零动态内存分配测试（ODR 隔离，Release 下仍生效）。
# Standalone single-TU EKF functional and zero-malloc test (ODR-clean in Release).
add_executable(test_ekf utils/test_ekf.cpp)
target_include_directories(
  test_ekf PRIVATE . support $<TARGET_PROPERTY:xr,INTERFACE_INCLUDE_DIRECTORIES>
)
target_compile_definitions(
  test_ekf PRIVATE $<TARGET_PROPERTY:xr,INTERFACE_COMPILE_DEFINITIONS>
)
target_compile_features(test_ekf PRIVATE cxx_std_20)
add_test(NAME test_ekf COMMAND test_ekf)
set_tests_properties(test_ekf PROPERTIES TIMEOUT 10)

# 独立异常安全 OOM 回滚回归测试（独占覆写全局 operator new，不与其它测试目标冲突）。
# Standalone OOM rollback regression (owns global operator new without conflicting with
# other test targets).
add_executable(test_oom_rollback core/test_oom_rollback.cpp)
target_include_directories(
  test_oom_rollback PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}"
                            "${CMAKE_CURRENT_SOURCE_DIR}/support"
)
target_compile_features(test_oom_rollback PRIVATE cxx_std_20)
target_link_libraries(test_oom_rollback PRIVATE xr Threads::Threads)
if(LIBXR_SHARED_BUILD)
  set_target_properties(test_oom_rollback PROPERTIES ENABLE_EXPORTS ON)
endif()
add_test(NAME test_oom_rollback COMMAND test_oom_rollback)
set_tests_properties(test_oom_rollback PROPERTIES SKIP_RETURN_CODE 77 TIMEOUT 30)

# LinuxCANFD 自动化测试：需要 CAP_NET_ADMIN，不可用时退出 77 跳过。
# Automated LinuxCANFD test: exits 77 when CAP_NET_ADMIN/vcan is unavailable.
if(_xr_driver STREQUAL "linux")
  add_executable(test_linux_can driver/linux_can_vcan.cpp)
  target_include_directories(test_linux_can PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")
  target_link_libraries(test_linux_can PRIVATE xr Threads::Threads)
  add_test(NAME test_linux_can COMMAND test_linux_can)
  set_tests_properties(test_linux_can PROPERTIES SKIP_RETURN_CODE 77 TIMEOUT 120)
endif()

# PowerManager 强符号覆盖与段回收防护测试。
# Standalone strong-hook test for PowerManager weak ELF overrides + GC resistance.
add_executable(test_power_hooks driver/test_power_hooks.cpp)
target_include_directories(
  test_power_hooks PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}"
                           "${CMAKE_CURRENT_SOURCE_DIR}/support"
)
target_link_libraries(test_power_hooks PRIVATE xr)
if(LIBXR_SHARED_BUILD)
  set_target_properties(test_power_hooks PROPERTIES ENABLE_EXPORTS ON)
elseif(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang" AND NOT APPLE)
  target_compile_options(test_power_hooks PRIVATE -ffunction-sections -fdata-sections)
  target_link_options(test_power_hooks PRIVATE -Wl,--gc-sections)
endif()
add_test(NAME test_power_hooks COMMAND test_power_hooks)
set_tests_properties(test_power_hooks PROPERTIES TIMEOUT 10)

# ---- 五个普通测试可执行程序 / Five normal test executables ----

xr_add_test_binary(
  xr_test_core
  support/main_core.cpp
  core/test_assert.cpp
  core/test_cb.cpp
  core/test_color.cpp
  core/test_def.cpp
  core/test_mem.cpp
  core/test_pipe.cpp
  core/test_string.cpp
  core/test_time.cpp
  core/test_type.cpp
  core/test_print.cpp
  core/test_make_sync.cpp
  core/test_read_port.cpp
  core/test_linux_stdio_print.cpp
  core/test_write_port.cpp
  core/test_write_stream.cpp
  structure/test_double_buffer.cpp
  structure/test_latest_snapshot.cpp
  structure/test_lockfree_list.cpp
  structure/test_object_pool.cpp
  structure/test_spsc_prefix.cpp
  structure/test_spsc_queue.cpp
  structure/test_rbt.cpp
  structure/test_slot_pool.cpp
  system/test_mutex.cpp
  system/test_semaphore.cpp
  system/test_thread.cpp
  system/test_timer.cpp
  utils/test_crc.cpp
  utils/test_cycle_value.cpp
  utils/test_ellipsoid_fit.cpp
  utils/test_encoder.cpp
  utils/test_inertia.cpp
  utils/test_kinematic.cpp
  utils/test_lpfilter.cpp
  utils/test_pid.cpp
  utils/test_serialized_service.cpp
  utils/test_transform.cpp
)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang|AppleClang")
  set_property(
    SOURCE utils/test_pid.cpp utils/test_cycle_value.cpp
    APPEND
    PROPERTY COMPILE_OPTIONS "-Wdouble-promotion" "-Werror"
  )
endif()
add_test(NAME xr_test_core COMMAND xr_test_core)
set_tests_properties(xr_test_core PROPERTIES TIMEOUT 120)
xr_add_direct_case_tests(xr_test_core timer_semantics timer_scheduler)

set(_xr_driver_test_sources
    driver/main.cpp
    driver/test_bus.cpp
    driver/test_driver_async_condition.cpp
    driver/test_linux_flash.cpp
    driver/test_linux_gpio.cpp
    driver/test_hardware_id.cpp
    driver/test_power.cpp
    driver/test_shared_resource.cpp
    driver/test_timebase.cpp
    driver/test_uart.cpp
)
if(_xr_driver STREQUAL "linux")
  list(APPEND _xr_driver_test_sources driver/linux_can_error.cpp)
endif()
xr_add_test_binary(xr_test_driver ${_xr_driver_test_sources})
xr_configure_fatal_hook(xr_test_driver)
if(_xr_driver STREQUAL "linux")
  target_compile_definitions(xr_test_driver PRIVATE LIBXR_TEST_HAS_LINUX_CAN_ERROR=1)
endif()
add_test(NAME xr_test_driver COMMAND xr_test_driver)
set_tests_properties(xr_test_driver PROPERTIES TIMEOUT 60)
xr_add_direct_case_tests(
  xr_test_driver
  timebase
  linux_flash
  uart_rx_space
  uart_tx_partial
  uart_block_timeout
  uart_callback_write
  uart_stream_config
  uart_reconnect
  uart_partial_disconnect
  uart_initial_recovery
)

xr_add_test_binary(
  xr_test_middleware
  middleware/main.cpp
  middleware/test_database.cpp
  middleware/test_linux_database_raw.cpp
  middleware/test_linux_database_sequential.cpp
  middleware/test_event.cpp
  middleware/test_logger.cpp
  middleware/test_packet.cpp
  middleware/test_linux_shm_topic.cpp
  middleware/test_runtime.cpp
  middleware/test_topic.cpp
  middleware/test_ramfs.cpp
  middleware/test_command.cpp
  middleware/test_display.cpp
  middleware/test_input.cpp
  middleware/test_integration.cpp
)
add_test(NAME xr_test_middleware COMMAND xr_test_middleware --exclude-group terminal)
set_tests_properties(xr_test_middleware PROPERTIES TIMEOUT 60)
xr_add_direct_case_tests(
  xr_test_middleware linux_database_sequential linux_database_raw linux_shm_topic
)
set_tests_properties(linux_database_sequential linux_database_raw PROPERTIES TIMEOUT 180)

find_program(XR_TEST_SCRIPT_EXECUTABLE script)
if(XR_TEST_SCRIPT_EXECUTABLE)
  add_test(NAME xr_test_terminal
           COMMAND "${XR_TEST_SCRIPT_EXECUTABLE}" -q -e -c
                   "\"$<TARGET_FILE:xr_test_middleware>\" --group terminal" /dev/null
  )
else()
  message(
    STATUS
      "util-linux script not found; running xr_test_terminal with --no-platform-init."
  )
  add_test(NAME xr_test_terminal COMMAND xr_test_middleware --group terminal
                                         --no-platform-init
  )
endif()
set_tests_properties(xr_test_terminal PROPERTIES TIMEOUT 60)

xr_add_test_binary(
  xr_test_usb
  usb/main.cpp
  usb/test_usb_ep_slots.cpp
  usb/test_usb_ep.cpp
  usb/test_usb_ep_pool.cpp
  usb/test_usb_dev_core.cpp
  usb/test_usb_fsdev.cpp
  usb/test_usb_detach_timer.cpp
  usb/test_usb_core_contracts.cpp
  usb/test_cdc.cpp
  usb/test_dfu.cpp
  usb/test_gsusb.cpp
  usb/test_hid.cpp
  usb/test_uac.cpp
)
xr_configure_fatal_hook(xr_test_usb)
add_test(NAME xr_test_usb COMMAND xr_test_usb)
set_tests_properties(xr_test_usb PROPERTIES TIMEOUT 120)
xr_add_direct_case_tests(xr_test_usb usb_ep)

xr_add_test_binary(
  xr_test_debug
  debug/main.cpp
  debug/test_dap.cpp
  debug/test_swd_protocol.cpp
  debug/test_jtag_protocol.cpp
  debug/test_swd_general_gpio.cpp
  debug/test_jtag_general_gpio.cpp
  debug/test_swd_target.cpp
  debug/test_jtag_target.cpp
  debug/test_dap_fuzz.cpp
  debug/test_dap_replay.cpp
)
target_include_directories(xr_test_debug PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/debug")
target_compile_definitions(
  xr_test_debug PRIVATE DAP_REPLAY_DIR="${CMAKE_CURRENT_SOURCE_DIR}/debug/replay"
)
add_test(NAME xr_test_debug COMMAND xr_test_debug)
set_tests_properties(xr_test_debug PROPERTIES TIMEOUT 120)
add_test(NAME dap_fuzz COMMAND xr_test_debug --direct-case dap_fuzz)
set_tests_properties(dap_fuzz PROPERTIES TIMEOUT 300)
add_test(NAME dap_replay COMMAND xr_test_debug --direct-case dap_replay)
set_tests_properties(dap_replay PROPERTIES TIMEOUT 120)

# ---- CMake 脚本检查 / CMake script checks ----

add_test(
  NAME xrobot_freshness
  COMMAND
    "${CMAKE_COMMAND}" "-DWORK=${CMAKE_CURRENT_BINARY_DIR}/xrobot_freshness"
    "-DCHECK=${CMAKE_CURRENT_SOURCE_DIR}/../cmake/XRobotFreshness.cmake" -P
    "${CMAKE_CURRENT_SOURCE_DIR}/../tools/cmake/xrobot_freshness.cmake"
)
set_tests_properties(xrobot_freshness PROPERTIES TIMEOUT 60)

add_test(
  NAME keep_out_of_lto
  COMMAND
    "${CMAKE_COMMAND}" "-DWORK=${CMAKE_CURRENT_BINARY_DIR}/keep_out_of_lto"
    "-DCHECK=${CMAKE_CURRENT_SOURCE_DIR}/../cmake/keep_out_of_lto.cmake"
    "-DTEST_GENERATOR=${CMAKE_GENERATOR}" "-DTEST_MAKE_PROGRAM=${CMAKE_MAKE_PROGRAM}" -P
    "${CMAKE_CURRENT_SOURCE_DIR}/../tools/cmake/keep_out_of_lto.cmake"
)
set_tests_properties(keep_out_of_lto PROPERTIES TIMEOUT 60)

add_test(
  NAME config_options
  COMMAND
    "${CMAKE_COMMAND}" "-DWORK=${CMAKE_CURRENT_BINARY_DIR}/config_options"
    "-DREPO=${CMAKE_CURRENT_SOURCE_DIR}/.." "-DTEST_GENERATOR=${CMAKE_GENERATOR}"
    "-DTEST_MAKE_PROGRAM=${CMAKE_MAKE_PROGRAM}" -P
    "${CMAKE_CURRENT_SOURCE_DIR}/../tools/cmake/config_options.cmake"
)
set_tests_properties(config_options PROPERTIES TIMEOUT 120)
