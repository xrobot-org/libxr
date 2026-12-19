set(${PROJECT_NAME}_SYSTEM_SOURCES
    "${CMAKE_CURRENT_LIST_DIR}/libxr_system.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/../common/mutex.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/../common/semaphore.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/../common/thread.cpp"
)

target_sources(${PROJECT_NAME} PRIVATE ${${PROJECT_NAME}_SYSTEM_SOURCES})

target_include_directories(
  ${PROJECT_NAME} PUBLIC ${CMAKE_CURRENT_LIST_DIR} ${CMAKE_CURRENT_LIST_DIR}/../common
)

target_compile_definitions(${PROJECT_NAME} PUBLIC LIBXR_NOT_SUPPORT_MUTI_THREAD=1)
message(STATUS "Multi-thread support is disabled for system/webasm.")

if(NOT DEFINED XR_LOG_MESSAGE_MAX_LEN)
  set(XR_LOG_MESSAGE_MAX_LEN 256)
endif()
