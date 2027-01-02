if(NOT TARGET ${PROJECT_NAME})
  message(FATAL_ERROR "Need LibXR to build.")
endif()

set(XRUSB_ALL_CPP
    "${CMAKE_CURRENT_LIST_DIR}/backend/fsdev.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/backend/fsdev_iso.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/core/desc_cfg.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/core/desc_dev.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/core/desc_str.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/core/ep.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/core/ep_pipelined.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/core/ep_pool.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/core/ep_single.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/core/ep_slots.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/core/usb_detach_timer.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/core/usb_service.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/device/bos/winusb_msos20_feature.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/device/cdc/cdc_base.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/device/cdc/cdc_to_uart.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/device/cdc/cdc_uart.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/device/dap/daplink_v2_framing.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/device/dap/daplink_v2_jtag.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/device/dap/daplink_v2_wake.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/device/dev_core.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/device/device_class.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/device/device_composition.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/device/dfu/dfu_bootloader.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/device/dfu/dfu_def.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/device/dfu/dfu_runtime.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/device/hid/hid.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/device/hid/hid_keyboard.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/device/hid/hid_mouse.cpp"
)

# Current USB code still uses short cross-subtree includes, so keep the required roots
# explicit instead of recursively exporting every future nested directory.
set(XRUSB_INCLUDE_DIRS
  ${CMAKE_CURRENT_LIST_DIR}
  ${CMAKE_CURRENT_LIST_DIR}/core
  ${CMAKE_CURRENT_LIST_DIR}/device
  ${CMAKE_CURRENT_LIST_DIR}/device/bos
  ${CMAKE_CURRENT_LIST_DIR}/device/cdc
  ${CMAKE_CURRENT_LIST_DIR}/device/dap
  ${CMAKE_CURRENT_LIST_DIR}/device/dfu
  ${CMAKE_CURRENT_LIST_DIR}/device/gsusb
  ${CMAKE_CURRENT_LIST_DIR}/device/hid
  ${CMAKE_CURRENT_LIST_DIR}/device/uac
)

target_include_directories(${PROJECT_NAME}
  PUBLIC ${XRUSB_INCLUDE_DIRS}
)

target_sources(${PROJECT_NAME}
  PRIVATE ${XRUSB_ALL_CPP}
)
