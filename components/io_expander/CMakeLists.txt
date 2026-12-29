idf_component_register(
    SRCS "aw9523b.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_driver_gpio driver bsp_display
)
