set(srcs
    "app_main.cpp"
    "boot_button.cpp"
    "event_store.cpp"
    "gate_task.cpp"
    "settings_store.cpp"
    "status_led.cpp"
)

set(requires console esp_driver_gpio esp_driver_rmt esp_hal_wdt esp_hw_support esp_timer nvs_flash gate_core)

# Kconfig values are known here in the normal pass, so sources may depend on them.
# GATE_DEMO builds demo_gate.cpp in place of reed_in.cpp and relay_out.cpp (see demo_gate.h).
if(CONFIG_GATE_DEMO)
    list(APPEND srcs "demo_gate.cpp")
else()
    list(APPEND srcs "reed_in.cpp" "relay_out.cpp")
endif()
if(CONFIG_GATE_SIM)
    list(APPEND srcs "sim_console.cpp")
else()
    list(APPEND srcs "matter_app.cpp" "setup_code.cpp" "web_ui.cpp")
endif()

# REQUIRES are expanded before sdkconfig is loaded, so they follow the build property set by the
# project CMakeLists.txt instead of a Kconfig option.
idf_build_get_property(gate_with_matter GATE_WITH_MATTER)
if(gate_with_matter)
    list(APPEND requires esp_app_format esp_http_server esp_matter esp_netif esp_wifi lg_core mbedtls)
endif()

idf_component_register(
    SRCS ${srcs}
    INCLUDE_DIRS "."
    REQUIRES ${requires}
)

target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Wextra -Werror)

if(gate_with_matter)
    # The device page is stored and sent compressed. Built in every Matter build, including those that leave
    # the page off with an empty password: the symbols are only referenced by web_ui.cpp.
    idf_build_get_property(python PYTHON)
    set(page_source "${CMAKE_CURRENT_SOURCE_DIR}/web_ui_page.html")
    set(page_gzip "${CMAKE_CURRENT_BINARY_DIR}/web_ui_page.html.gz")
    add_custom_command(
        OUTPUT "${page_gzip}"
        COMMAND "${python}" "${CMAKE_CURRENT_SOURCE_DIR}/gzip_file.py" "${page_source}" "${page_gzip}"
        DEPENDS "${page_source}" "${CMAKE_CURRENT_SOURCE_DIR}/gzip_file.py"
        VERBATIM
    )
    target_add_binary_data(${COMPONENT_LIB} "${page_gzip}" BINARY DEPENDS "${page_gzip}")
endif()
