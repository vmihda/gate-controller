#include "settings_store.h"

#include <cstddef>

#include <esp_log.h>
#include <esp_system.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <nvs.h>
#include <sdkconfig.h>

#include "event_store.h"

namespace {

const char *const TAG = "settings";

// The demo build has its own namespace: its short travel times (15, 15, 2 s) must never reach a production
// build flashed later onto the same device, and saved production values must not reach the demo model.
#if CONFIG_GATE_DEMO
constexpr const char *settings_namespace = "gate_demo";
#else
constexpr const char *settings_namespace = "gate_settings";
#endif
constexpr const char *settings_key = "v1";
constexpr const char *boot_namespace = "gate_boot";
constexpr const char *boot_count_key = "count";
constexpr const char *boot_reason_key = "reason";

StaticSemaphore_t s_mutex_storage;
SemaphoreHandle_t s_mutex;
gate_settings_t s_settings{};
uint32_t s_boot_count;
int32_t s_reset_reason;

// Scoped lock of s_mutex.
class Lock {
public:
    Lock() { xSemaphoreTake(s_mutex, portMAX_DELAY); }
    ~Lock() { xSemaphoreGive(s_mutex); }
    Lock(const Lock &) = delete;
    Lock &operator=(const Lock &) = delete;
};

// Closes the NVS handle at the end of the scope.
class NvsHandle {
public:
    explicit NvsHandle(const char *name, nvs_open_mode_t mode) : err_(nvs_open(name, mode, &handle_)) {}
    ~NvsHandle()
    {
        if (err_ == ESP_OK) {
            nvs_close(handle_);
        }
    }
    NvsHandle(const NvsHandle &) = delete;
    NvsHandle &operator=(const NvsHandle &) = delete;

    [[nodiscard]] esp_err_t open_error() const { return err_; }
    [[nodiscard]] nvs_handle_t get() const { return handle_; }

private:
    nvs_handle_t handle_{};
    esp_err_t err_;
};

bool load_settings(gate_settings_t *out)
{
    const NvsHandle nvs{settings_namespace, NVS_READONLY};
    if (nvs.open_error() != ESP_OK) {
        return false;
    }
    gate_settings_t loaded{};
    size_t length = sizeof(loaded);
    if (nvs_get_blob(nvs.get(), settings_key, &loaded, &length) != ESP_OK || length != sizeof(loaded) ||
        !gate_settings_validate(&loaded)) {
        return false;
    }
    *out = loaded;
    return true;
}

esp_err_t save_settings(const gate_settings_t &settings)
{
    const NvsHandle nvs{settings_namespace, NVS_READWRITE};
    if (nvs.open_error() != ESP_OK) {
        return nvs.open_error();
    }
    esp_err_t err = nvs_set_blob(nvs.get(), settings_key, &settings, sizeof(settings));
    if (err == ESP_OK) {
        err = nvs_commit(nvs.get());
    }
    return err;
}

// Adds this start to the count in NVS and keeps the reason. The count stays 0 when NVS cannot be read.
void count_boot()
{
    s_reset_reason = static_cast<int32_t>(esp_reset_reason());
    const NvsHandle nvs{boot_namespace, NVS_READWRITE};
    if (nvs.open_error() != ESP_OK) {
        ESP_LOGE(TAG, "boot count not stored: %s", esp_err_to_name(nvs.open_error()));
        return;
    }
    uint32_t count = 0;
    const esp_err_t read_err = nvs_get_u32(nvs.get(), boot_count_key, &count);
    if (read_err != ESP_OK && read_err != ESP_ERR_NVS_NOT_FOUND) {
        ESP_LOGE(TAG, "boot count not read: %s", esp_err_to_name(read_err));
        return;
    }
    ++count;
    esp_err_t err = nvs_set_u32(nvs.get(), boot_count_key, count);
    if (err == ESP_OK) {
        err = nvs_set_i32(nvs.get(), boot_reason_key, s_reset_reason);
    }
    if (err == ESP_OK) {
        err = nvs_commit(nvs.get());
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "boot count not stored: %s", esp_err_to_name(err));
    }
    s_boot_count = count;
}

}  // namespace

esp_err_t settings_store_init()
{
    s_mutex = xSemaphoreCreateMutexStatic(&s_mutex_storage);
    if (s_mutex == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }

    gate_settings_t settings{};
    if (!load_settings(&settings)) {
        settings_store_defaults(&settings);
        ESP_LOGW(TAG, "using default settings");
        event_store_add(EVENT_SETTINGS_DEFAULTED, 0);
        // Stored, so the next start finds them and does not report the defaults again.
        const esp_err_t err = save_settings(settings);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "default settings not stored: %s", esp_err_to_name(err));
        }
    }
    {
        const Lock lock;
        s_settings = settings;
    }

    count_boot();
    ESP_LOGW(TAG, "start number %u, reset reason %d", static_cast<unsigned>(s_boot_count),
             static_cast<int>(s_reset_reason));
    return ESP_OK;
}

void settings_store_get(gate_settings_t *out)
{
    const Lock lock;
    *out = s_settings;
}

void settings_store_defaults(gate_settings_t *out)
{
#if CONFIG_GATE_DEMO
    gate_settings_demo_defaults(out);  // the same values the model of demo_gate starts with
#else
    gate_settings_defaults(out);
#endif
}

esp_err_t settings_store_set(const gate_settings_t *s)
{
    if (s == nullptr || !gate_settings_validate(s)) {
        return ESP_ERR_INVALID_ARG;
    }
    const gate_settings_t settings = *s;
    const Lock lock;  // held over the write too: two callers cannot leave NVS and the copy different
    const esp_err_t err = save_settings(settings);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "settings not stored: %s", esp_err_to_name(err));
        return err;
    }
    s_settings = settings;
    return ESP_OK;
}

uint32_t settings_store_boot_count()
{
    return s_boot_count;
}

int32_t settings_store_reset_reason()
{
    return s_reset_reason;
}
