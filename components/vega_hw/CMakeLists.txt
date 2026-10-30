# (fase 21) componente vega_hw: ver _NOTAS_ASISTENTE/40_MAPA_CODIGO.md
idf_component_register(
    SRCS "vega_hw.cpp"
    INCLUDE_DIRS "include"
    REQUIRES vega_config espressif__i2c_bus freertos esp_timer esp_system driver esp_adc nvs_flash esp_rom log esp_driver_usb_serial_jtag vfs esp_simplefoc sh2_bno08x
)
