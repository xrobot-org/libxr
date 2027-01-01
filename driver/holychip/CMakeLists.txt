set(${PROJECT_NAME}_DRIVER_CPP_SOURCES
    "${CMAKE_CURRENT_LIST_DIR}/hc32_can.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/hc32_gpio.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/hc32_timebase.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/hc32_uart.cpp"
)

target_sources(${PROJECT_NAME} PRIVATE ${${PROJECT_NAME}_DRIVER_CPP_SOURCES})

target_include_directories(${PROJECT_NAME} PUBLIC ${CMAKE_CURRENT_LIST_DIR})
