if(NOT TARGET ${PROJECT_NAME})
  message(FATAL_ERROR "Need LibXR to build.")
endif()

set(XR_CORE_SUBDIR_CPP
    "${CMAKE_CURRENT_LIST_DIR}/assert/fatal_error.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/print/writer_runtime.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/rw/async_request.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/rw/make_sync.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/rw/read_port.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/rw/stdio.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/rw/write_port.cpp"
)

target_sources(${PROJECT_NAME}
  PRIVATE ${XR_CORE_SUBDIR_CPP}
)
