set(${PROJECT_NAME}_DRIVER_CPP_SOURCES
    "${CMAKE_CURRENT_LIST_DIR}/stm32_adc.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/stm32_adc_gpdma.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/stm32_can.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/stm32_canfd.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/stm32_dac.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/stm32_flash.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/stm32_gpio.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/stm32_hal_tick.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/stm32_hardware_id.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/stm32_i2c.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/stm32_i2c_wrap.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/stm32_power.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/stm32_pwm.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/stm32_spi.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/stm32_timebase.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/stm32_uart.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/stm32_uart_gpdma.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/stm32_uart_map.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/stm32_uart_wrap.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/stm32_usb_fsdev.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/stm32_usb_fsdev_iso.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/stm32_usb_otg.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/stm32_usb_wrap.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/stm32_watchdog.cpp"
)

set(${PROJECT_NAME}_DRIVER_C_SOURCES "${CMAKE_CURRENT_LIST_DIR}/stm32_atomic_shim.c"
                                     "${CMAKE_CURRENT_LIST_DIR}/stm32_flash_nmi.c"
)

target_sources(
  ${PROJECT_NAME}
  PRIVATE ${${PROJECT_NAME}_DRIVER_CPP_SOURCES}
  PRIVATE ${${PROJECT_NAME}_DRIVER_C_SOURCES}
)

# 原子补丁提供编译期可能新生成的 __atomic_* 符号，须关闭 LTO 以保持原生目标文件可见。
# Atomic shims satisfy compiler-synthesized __atomic_* calls during LTO codegen; keep
# them as native objects with -fno-lto.
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
  set_property(
    SOURCE "${CMAKE_CURRENT_LIST_DIR}/stm32_atomic_shim.c"
    APPEND
    PROPERTY COMPILE_OPTIONS "-fno-lto"
  )
endif()

target_include_directories(${PROJECT_NAME} PUBLIC ${CMAKE_CURRENT_LIST_DIR})

# USB, UART & I2C: wrap HAL entry points so CubeMX-generated *_it.c / init stay untouched.
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang" OR CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_link_options(
    ${PROJECT_NAME} INTERFACE "-Wl,--wrap=HAL_PCD_Init" "-Wl,--wrap=HAL_PCD_IRQHandler"
    "-Wl,--wrap=HAL_UART_IRQHandler" "-Wl,--wrap=HAL_I2C_EV_IRQHandler"
    "-Wl,--wrap=HAL_I2C_ER_IRQHandler"
  )
endif()

# Bare metal only: the HAL tick drives DriverAsyncCondition::OnTick (__wrap_HAL_IncTick,
# see stm32_timebase.hpp). Under FreeRTOS or ThreadX the system layer provides the tick
# and HAL_IncTick is not wrapped.
if(_xr_system STREQUAL "none")
  if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang" OR CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_link_options(${PROJECT_NAME} INTERFACE "-Wl,--wrap=HAL_IncTick")
  endif()
  xr_keep_sources_out_of_lto("(^|/)stm32[a-z0-9]+x_hal\\.c$" REQUIRED)
  xr_keep_sources_out_of_lto("driver/st/stm32_hal_tick\\.cpp$" REQUIRED)
endif()

# The HAL sources that define wrapped functions and the wrapper translation units stay
# out of link-time optimization (see cmake/keep_out_of_lto.cmake).
xr_keep_sources_out_of_lto("(^|/)stm32[a-z0-9]+x_hal_pcd\\.c$")
xr_keep_sources_out_of_lto("driver/st/stm32_usb_wrap\\.cpp$" REQUIRED)
xr_keep_sources_out_of_lto("(^|/)stm32[a-z0-9]+x_hal_uart\\.c$")
xr_keep_sources_out_of_lto("driver/st/stm32_uart_wrap\\.cpp$" REQUIRED)
xr_keep_sources_out_of_lto("(^|/)stm32[a-z0-9]+x_hal_i2c\\.c$")
xr_keep_sources_out_of_lto("driver/st/stm32_i2c_wrap\\.cpp$" REQUIRED)
