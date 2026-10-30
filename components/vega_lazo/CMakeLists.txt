# (fase 21) componente vega_lazo: ver _NOTAS_ASISTENTE/40_MAPA_CODIGO.md
idf_component_register(
    SRCS "vega_lazo.cpp"
    INCLUDE_DIRS "include"
    REQUIRES vega_config vega_hw mando_bp32 freertos esp_timer esp_system driver esp_adc nvs_flash esp_rom log esp_driver_usb_serial_jtag vfs esp_simplefoc sh2_bno08x
)
