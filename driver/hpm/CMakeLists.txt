set(${PROJECT_NAME}_DRIVER_CPP_SOURCES
    "${CMAKE_CURRENT_LIST_DIR}/hpm_dma.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/hpm_gpio.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/hpm_hardware_id.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/hpm_i2c.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/hpm_power.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/hpm_pwm.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/hpm_timebase.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/hpm_usb.cpp"
)

target_sources(${PROJECT_NAME} PRIVATE ${${PROJECT_NAME}_DRIVER_CPP_SOURCES})

target_include_directories(${PROJECT_NAME} PUBLIC ${CMAKE_CURRENT_LIST_DIR})
