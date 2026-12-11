idf_component_register(SRCS "src/lcd_i2c.c" "src/lcd_i2c_bus.c"
                       INCLUDE_DIRS "include"
                       REQUIRES driver esp_rom freertos)
