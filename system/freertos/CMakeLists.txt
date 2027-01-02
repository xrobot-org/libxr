set(${PROJECT_NAME}_SYSTEM_SOURCES
    "${CMAKE_CURRENT_LIST_DIR}/libxr_system.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/mutex.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/semaphore.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/thread.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/tick.cpp"
)

target_sources(${PROJECT_NAME} PRIVATE ${${PROJECT_NAME}_SYSTEM_SOURCES})

target_include_directories(${PROJECT_NAME} PUBLIC ${CMAKE_CURRENT_LIST_DIR})

# Tick source of DriverAsyncCondition (tick.cpp, see libxr_system.hpp). ESP-IDF uses the
# IDF tick hook instead and is not wrapped.
if(NOT _xr_driver STREQUAL "esp")
  target_link_options(${PROJECT_NAME} INTERFACE "-Wl,--wrap=xTaskIncrementTick")
  # tasks.c defines the wrapped function and tick.cpp defines the wrapper (see
  # cmake/keep_out_of_lto.cmake).
  xr_keep_sources_out_of_lto("(^|/)tasks\\.c$" REQUIRED)
  xr_keep_sources_out_of_lto("system/freertos/tick\\.cpp$" REQUIRED)
endif()
