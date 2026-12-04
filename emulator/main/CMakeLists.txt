idf_component_register(
    SRCS "app_main.c" "emu_console.c" "emu_logic.c" "pp_input.c"
    INCLUDE_DIRS "."
    REQUIRES console esp_timer esp_driver_gpio freertos)
