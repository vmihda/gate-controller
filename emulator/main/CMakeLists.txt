idf_component_register(
    SRCS "app_main.c" "emu_console.c" "emu_logic.c" "sbs_input.c" "reed_out.c"
    INCLUDE_DIRS "."
    REQUIRES console esp_timer esp_driver_gpio freertos lg_core)
