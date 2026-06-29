idf_component_register(SRCS "main.c" "display.c" "sgp30.c"
                       INCLUDE_DIRS "."
                       REQUIRES esp_lcd lvgl esp_timer driver esp_driver_i2c)
