set(srcs "app_main.c" "radio_tx.c" "pp_mac.c")
# the display drivers always: IDF resolves component requirements before the sdkconfig is known
set(reqs esp_sdr sdr_os dect_phy esp_timer nvs_flash esp_hw_support esp_system esp_lcd esp_driver_gpio esp_driver_ledc esp_driver_i2c)
if(CONFIG_DECT_PANEL_CROWPANEL_35)
    list(APPEND srcs "lcd_crowpanel35.c" "touch_crowpanel35.c" "ui.c")
else()
    list(APPEND srcs "ui_none.c")
endif()
idf_component_register(SRCS ${srcs}
                       INCLUDE_DIRS "."
                       REQUIRES ${reqs})
