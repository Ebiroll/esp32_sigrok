# Sources for the Rigol (SCPI over TCP) emulation, which is the default
# configuration in app-config.h. The SUMP/OLS sources (esp32_sump.c,
# sump_server.c, read_chars.c), the TFT preview (draw_osc.c) and the DMA
# experiments (sampler.c, collector.c) use ESP32-only peripherals and drivers
# removed from ESP-IDF 6, so they are not built.
idf_build_get_property(target IDF_TARGET)
if(target STREQUAL "esp32s31")
    set(parlio esp_driver_parlio esp_hal_parlio)    # digital_dma.c
endif()
idf_component_register(
    SRCS
        "analog.c"
        "digital_dma.c"
        "board_power.c"
        "fpga_la.c"
        "app_main.c"
        "display.c"
        "siggen.c"
        "wifi_sta.c"
        "usb_scpi.c"
        "scpi-def.c"
        "scpi_sock_server.c"
    INCLUDE_DIRS "."
    REQUIRES
        libscpi
        esp_wifi
        esp_netif
        esp_event
        esp_timer
        esp_adc
        esp_lcd
        esp_driver_gpio
        esp_driver_uart
        esp_driver_ledc
        esp_driver_spi
        esp_driver_rmt
        esp_driver_dac
        esp_driver_gptimer
        esp_driver_i2c
        esp_driver_usb_serial_jtag
        vfs
        ${parlio}
        nvs_flash
        lwip
)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wno-unused-variable -Wno-unused-function
                       -Wno-format -Wno-return-type -Wno-implicit-function-declaration)
