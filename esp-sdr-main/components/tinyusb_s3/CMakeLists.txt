# TinyUSB 0.21.0~2 from Espressif's component registry (component hash 16c8d774...41e7, MIT),
# reduced to what a CDC and HID device on the ESP32-S3 needs. The files under src/ are unchanged,
# tusb_config.h is ours. The folder is not called tinyusb, because that would replace the managed
# component that the ESP32-S31 streaming build uses.
if(NOT IDF_TARGET STREQUAL "esp32s3")
    idf_component_register()
    return()
endif()
idf_component_register(SRCS "src/tusb.c" "src/common/tusb_fifo.c" "src/device/usbd.c"
        "src/class/cdc/cdc_device.c" "src/class/hid/hid_device.c"
        "src/portable/synopsys/dwc2/dcd_dwc2.c" "src/portable/synopsys/dwc2/dwc2_common.c"
    INCLUDE_DIRS "src" "."
    REQUIRES freertos esp_hw_support soc)
target_compile_options(${COMPONENT_LIB} PUBLIC "-DCFG_TUSB_MCU=OPT_MCU_ESP32S3")
