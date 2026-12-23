# ui_lcd: the status screen's display layer (ST7789 over esp_lcd, text lines, BOOT button, optional RGB LED). Apps give it
# their content (include/ui_lcd.h). Nothing here is linked unless an app calls it.
idf_component_register(SRCS "ui_lcd.c" INCLUDE_DIRS "include"
                       REQUIRES esp_lcd esp_driver_spi esp_driver_gpio esp_driver_rmt esp_timer sdr_os)
