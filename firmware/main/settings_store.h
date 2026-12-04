// The gate settings and the boot count in NVS. They have their own NVS namespaces, so the Matter factory
// reset (BOOT held 5 s) leaves them alone.
#pragma once

#include <cstdint>

#include <esp_err.h>

#include "gate_settings.h"

// Needs nvs_flash_init() done. Reads NVS "gate_settings"/"v1" ("gate_demo"/"v1" in the demo build, so demo
// and production values never mix on one device). When the blob is missing, of another size or
// fails gate_settings_validate, the settings are the defaults of this build (settings_store_defaults) and
// EVENT_SETTINGS_DEFAULTED goes to the event log; the defaults are also written, so the next start finds
// them. Then counts this start and stores it with esp_reset_reason() in NVS "gate_boot",
// and logs the start number with ESP_LOGW. A failed NVS access is logged and does not fail the start: the
// settings stay usable from RAM. Returns an error only when the module cannot work at all.
[[nodiscard]] esp_err_t settings_store_init();

// Any task, after settings_store_init.
void settings_store_get(gate_settings_t *out);

// The defaults of this build: gate_settings_demo_defaults under CONFIG_GATE_DEMO, else gate_settings_defaults.
void settings_store_defaults(gate_settings_t *out);

// Any task. Validates, writes NVS and then updates the copy settings_store_get returns. ESP_ERR_INVALID_ARG
// when `s` is invalid, the NVS error when the write fails; nothing changes in both cases. It does not tell
// the gate task and adds no event: the caller does.
[[nodiscard]] esp_err_t settings_store_set(const gate_settings_t *s);

// The number of this start, counted from 1 after an erase of the flash. 0 when NVS could not be read.
[[nodiscard]] uint32_t settings_store_boot_count();

// The esp_reset_reason_t of this start, as stored in NVS.
[[nodiscard]] int32_t settings_store_reset_reason();
