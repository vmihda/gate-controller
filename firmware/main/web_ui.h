// The device page (GET /, web_ui_page.html) and its HTTP API on the home network: status, settings, the event
// log and, in the demo build, the controls of the simulated gate. Every path needs the Basic password of this
// unit (CONFIG_GATE_WEB_PASSWORD); a POST also needs the X-Gate-Request header. No path sends a gate command.
#pragma once

#include <esp_err.h>

// Without a page password the page stays off: logs an error and returns ESP_OK. Otherwise starts the HTTP
// server; an error leaves the gate running (app_main only logs it).
[[nodiscard]] esp_err_t web_ui_start();
