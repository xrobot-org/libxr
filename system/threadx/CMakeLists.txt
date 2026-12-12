set(${PROJECT_NAME}_SYSTEM_SOURCES
    "${CMAKE_CURRENT_LIST_DIR}/libxr_system.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/mutex.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/semaphore.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/thread.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/tick.cpp"
)

target_sources(${PROJECT_NAME} PRIVATE ${${PROJECT_NAME}_SYSTEM_SOURCES})

target_include_directories(${PROJECT_NAME} PUBLIC ${CMAKE_CURRENT_LIST_DIR})

target_compile_definitions(
  ${PROJECT_NAME} PUBLIC UX_DEVICE_CLASS_CDC_ACM_TRANSMISSION_DISABLE=1
)

# Tick source of DriverAsyncCondition (tick.cpp, see libxr_system.hpp). The wrapped
# function is defined in assembly, so LTO does not apply to it; tick.cpp still stays out
# of LTO (see cmake/keep_out_of_lto.cmake).
target_link_options(${PROJECT_NAME} INTERFACE "-Wl,--wrap=_tx_timer_interrupt")
xr_keep_sources_out_of_lto("system/threadx/tick\\.cpp$" REQUIRED)
