#include "web_ui.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include <esp_app_desc.h>
#include <esp_http_server.h>
#include <esp_log.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <esp_wifi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <mbedtls/base64.h>
#include <sdkconfig.h>

#include "event_store.h"
#include "gate_settings.h"
#include "gate_task.h"
#include "settings_store.h"
#include "web_json.h"
#if CONFIG_GATE_DEMO
#include "demo_gate.h"
#endif

namespace {

const char *const TAG = "web_ui";

// The page, gzip-compressed at build time from web_ui_page.html (see CMakeLists.txt).
extern const char PAGE_GZ_START[] asm("_binary_web_ui_page_html_gz_start");
extern const char PAGE_GZ_END[] asm("_binary_web_ui_page_html_gz_end");

// The page runs one inline script and style, loads nothing and talks only to its own device. Anything else,
// such as a script from another origin, is refused by the browser.
constexpr char page_csp[] =
    "default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; connect-src 'self'; "
    "img-src data:; base-uri 'none'; form-action 'none'; frame-ancestors 'none'";

constexpr bool page_off = sizeof(CONFIG_GATE_WEB_PASSWORD) <= 1;
constexpr size_t auth_max_bytes = 128;
// The longest valid form, "open_s=90&close_s=90&delay_s=10", is 31 bytes.
constexpr size_t settings_body_max_bytes = 64;
// "from=" and a uint32_t, with room for a little more; a longer query reads as none.
constexpr size_t query_max_bytes = 32;
constexpr int max_recv_timeouts = 3;
constexpr TickType_t failed_login_delay = pdMS_TO_TICKS(500);
// The JSON buffer (WEB_JSON_BYTES) and the log records live on the handler stack.
constexpr size_t server_stack_bytes = 8192;
constexpr uint16_t server_max_sockets = 3;
constexpr uint16_t server_recv_timeout_s = 10;
constexpr unsigned server_priority = 5;
static_assert(server_priority < gate_task_priority, "the page must never hold up the gate task");
constexpr int64_t us_per_s = 1000000;

// "Basic " and base64("admin:<password>"), zero-padded to the full size so that the check always compares
// every byte. Written in web_ui_start before the server starts, only read afterwards.
std::array<char, auth_max_bytes> s_expected_auth{};

bool build_expected_auth()
{
    std::array<char, auth_max_bytes> credentials{};
    const int length = std::snprintf(credentials.data(), credentials.size(), "admin:%s", CONFIG_GATE_WEB_PASSWORD);
    if (length <= 0 || static_cast<size_t>(length) >= credentials.size()) {
        return false;
    }
    constexpr char prefix[] = "Basic ";
    constexpr size_t prefix_len = sizeof(prefix) - 1;
    std::memcpy(s_expected_auth.data(), prefix, prefix_len);
    size_t written = 0;
    // The last byte stays NUL, so a received header of the same text compares equal to the end.
    return mbedtls_base64_encode(reinterpret_cast<unsigned char *>(s_expected_auth.data() + prefix_len),
                                 s_expected_auth.size() - prefix_len - 1, &written,
                                 reinterpret_cast<const unsigned char *>(credentials.data()),
                                 static_cast<size_t>(length)) == 0;
}

// Compares every byte of both buffers, so the time depends neither on where they differ nor on the length
// of the received text.
bool equal_in_constant_time(const std::array<char, auth_max_bytes> &a, const std::array<char, auth_max_bytes> &b)
{
    unsigned char difference = 0;
    for (size_t i = 0; i < a.size(); i++) {
        difference |= static_cast<unsigned char>(a[i] ^ b[i]);
    }
    return difference == 0;
}

esp_err_t send_error(httpd_req_t *req, const char *status, const char *text)
{
    httpd_resp_set_status(req, status);
    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    return httpd_resp_sendstr(req, text);
}

esp_err_t send_ok(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    return httpd_resp_sendstr(req, "ok");
}

// `length` is what a web_json function returned: -1 when the response did not fit.
esp_err_t send_json(httpd_req_t *req, const char *json, int length)
{
    if (length < 0) {
        ESP_LOGE(TAG, "%s: the response does not fit in %u bytes", req->uri, WEB_JSON_BYTES);
        return send_error(req, HTTPD_500, "Ошибка устройства");
    }
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, json, length);
}

bool is_authorized(httpd_req_t *req)
{
    std::array<char, auth_max_bytes> received{};
    // A header too long for the buffer is not read (ESP_ERR_HTTPD_RESULT_TRUNC) and fails like a wrong one.
    const bool has_header =
        httpd_req_get_hdr_value_str(req, "Authorization", received.data(), received.size()) == ESP_OK;
    if (has_header && equal_in_constant_time(received, s_expected_auth)) {
        return true;
    }
    // Slows down password guessing: requests run one at a time in the server task.
    vTaskDelay(failed_login_delay);
    httpd_resp_set_hdr(req, "WWW-Authenticate", "Basic realm=\"Gate controller\"");
    send_error(req, "401 Unauthorized", "Нужен пароль");
    return false;
}

// A browser cannot add this header to a cross-site request without a preflight, which the device does not
// answer, so other websites cannot send a POST to the page with the owner's saved password.
bool has_request_header(httpd_req_t *req)
{
    if (httpd_req_get_hdr_value_len(req, "X-Gate-Request") > 0) {
        return true;
    }
    send_error(req, "403 Forbidden", "Недопустимый запрос");
    return false;
}

// The checks every handler starts with, in this order: the password, then for a POST the request header.
// False when the error response is already sent.
bool request_allowed(httpd_req_t *req)
{
    if (!is_authorized(req)) {
        return false;
    }
    return req->method != static_cast<int>(HTTP_POST) || has_request_header(req);
}

// Receives up to `capacity` bytes, tolerating brief pauses from the sender.
int receive_some(httpd_req_t *req, char *buffer, size_t capacity)
{
    for (int attempt = 0; attempt < max_recv_timeouts; attempt++) {
        const int received = httpd_req_recv(req, buffer, capacity);
        if (received != HTTPD_SOCK_ERR_TIMEOUT) {
            return received;
        }
    }
    return HTTPD_SOCK_ERR_TIMEOUT;
}

esp_err_t handle_page(httpd_req_t *req)
{
    if (!request_allowed(req)) {
        return ESP_OK;
    }
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Content-Encoding", "gzip");
    httpd_resp_set_hdr(req, "X-Frame-Options", "DENY");
    httpd_resp_set_hdr(req, "X-Content-Type-Options", "nosniff");
    httpd_resp_set_hdr(req, "Content-Security-Policy", page_csp);
    // The page and the JSON keys change together with the firmware: never reuse a stored page.
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, PAGE_GZ_START, PAGE_GZ_END - PAGE_GZ_START);
}

esp_err_t handle_status(httpd_req_t *req)
{
    if (!request_allowed(req)) {
        return ESP_OK;
    }
    const web_gate_t gate = gate_task_page_snapshot();

    web_device_t device{};
    device.uptime_s = static_cast<uint32_t>(esp_timer_get_time() / us_per_s);
    device.boots = settings_store_boot_count();
    device.min_free_heap = esp_get_minimum_free_heap_size();
    // In bytes: ESP-IDF counts task stacks in bytes.
    device.server_stack_free = uxTaskGetStackHighWaterMark(nullptr);
    device.reset_reason = settings_store_reset_reason();
    wifi_ap_record_t ap{};
    device.has_rssi = esp_wifi_sta_get_ap_info(&ap) == ESP_OK;
    device.rssi_dbm = device.has_rssi ? ap.rssi : int8_t{0};
    device.version = esp_app_get_description()->version;

#if CONFIG_GATE_DEMO
    const web_demo_t demo = demo_gate_state();
    const web_demo_t *const demo_or_null = &demo;
#else
    const web_demo_t *const demo_or_null = nullptr;
#endif

    std::array<char, WEB_JSON_BYTES> json{};
    const int length = web_json_status(&gate, &device, demo_or_null, json.data(), json.size());
    return send_json(req, json.data(), length);
}

esp_err_t handle_settings_get(httpd_req_t *req)
{
    if (!request_allowed(req)) {
        return ESP_OK;
    }
    gate_settings_t current{};
    settings_store_get(&current);
    gate_settings_t defaults{};
    settings_store_defaults(&defaults);

    std::array<char, WEB_JSON_BYTES> json{};
    const int length = web_json_settings(&current, &defaults, json.data(), json.size());
    return send_json(req, json.data(), length);
}

// One event per field that changed, with the new value in seconds.
void log_setting_changes(const gate_settings_t &before, const gate_settings_t &after)
{
    const auto add_if_changed = [](event_kind_t kind, uint16_t before_s, uint16_t after_s) {
        if (before_s != after_s) {
            event_store_add(kind, after_s);
        }
    };
    add_if_changed(EVENT_SETTING_OPEN_S, before.open_s, after.open_s);
    add_if_changed(EVENT_SETTING_CLOSE_S, before.close_s, after.close_s);
    add_if_changed(EVENT_SETTING_DELAY_S, before.delay_s, after.delay_s);
}

// The whole form is checked before anything changes: a bad or missing field leaves the settings as they were.
esp_err_t handle_settings_post(httpd_req_t *req)
{
    if (!request_allowed(req)) {
        return ESP_OK;
    }
    // Zero-filled and larger than the body, so the body ends with a NUL for the parser.
    std::array<char, settings_body_max_bytes> body{};
    if (req->content_len == 0 || req->content_len >= body.size()) {
        return send_error(req, HTTPD_400, "Неверный размер запроса");
    }
    size_t total = 0;
    while (total < req->content_len) {
        const int received = receive_some(req, body.data() + total, req->content_len - total);
        if (received <= 0) {
            return ESP_FAIL;  // the server closes the connection
        }
        total += static_cast<size_t>(received);
    }
    // A NUL inside the body would hide the rest of it from the parser.
    if (std::strlen(body.data()) != total) {
        return send_error(req, HTTPD_400, "Проверьте введённые значения");
    }

    gate_settings_t parsed{};
    if (!gate_settings_from_form(body.data(), &parsed)) {
        return send_error(req, HTTPD_400, "Проверьте введённые значения");
    }
    // Only this handler changes the settings, and the server runs one request at a time.
    gate_settings_t previous{};
    settings_store_get(&previous);
    const esp_err_t err = settings_store_set(&parsed);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "settings not saved: %s", esp_err_to_name(err));
        return send_error(req, HTTPD_500, "Ошибка записи в память устройства");
    }
    gate_task_set_settings(parsed);
    log_setting_changes(previous, parsed);
    ESP_LOGI(TAG, "settings saved: open %u s, close %u s, delay %u s", parsed.open_s, parsed.close_s,
             parsed.delay_s);
    return send_ok(req);
}

esp_err_t handle_log(httpd_req_t *req)
{
    if (!request_allowed(req)) {
        return ESP_OK;
    }
    std::array<char, query_max_bytes> query{};
    // No query, or one too long for the buffer: from 0, so the log starts at the oldest record kept.
    if (httpd_req_get_url_query_str(req, query.data(), query.size()) != ESP_OK) {
        query[0] = '\0';
    }
    const uint32_t from = web_json_parse_from(query.data());

    std::array<event_rec_t, WEB_LOG_MAX_ITEMS> records{};
    uint32_t first = 0;
    uint32_t next = 0;
    const size_t count = event_store_read(from, records.data(), records.size(), &first, &next);

    std::array<char, WEB_JSON_BYTES> json{};
    const int length = web_json_log(records.data(), count, first, next, json.data(), json.size());
    return send_json(req, json.data(), length);
}

#if CONFIG_GATE_DEMO
constexpr char demo_prefix[] = "/api/demo/";

struct demo_action {
    const char *name;
    void (*run)();
};

constexpr std::array<demo_action, 8> demo_actions{{
    {"obstacle", demo_gate_obstacle},
    {"photocell-on", [] { demo_gate_set_photocell(true); }},
    {"photocell-off", [] { demo_gate_set_photocell(false); }},
    {"stop-on", [] { demo_gate_set_stop_input(true); }},
    {"stop-off", [] { demo_gate_set_stop_input(false); }},
    {"fault-both", [] { demo_gate_set_reed_fault(LG_REED_BOTH_CLOSED); }},
    // The "closed" line cut: the safe-side fault, the gate can never read as closed.
    {"fault-cut", [] { demo_gate_set_reed_fault(LG_REED_CLOSED_CUT); }},
    {"fault-off", [] { demo_gate_set_reed_fault(LG_REED_OK); }},
}};

// The action named by the path after demo_prefix, without the query; nullptr when there is none such.
const demo_action *find_demo_action(const char *uri)
{
    constexpr size_t prefix_len = sizeof(demo_prefix) - 1;
    // An absolute-form request carries the scheme and the host in front of the path.
    if (std::strncmp(uri, demo_prefix, prefix_len) != 0) {
        return nullptr;
    }
    const char *const name = uri + prefix_len;
    const size_t name_len = std::strcspn(name, "?");
    for (const demo_action &action : demo_actions) {
        if (std::strlen(action.name) == name_len && std::strncmp(action.name, name, name_len) == 0) {
            return &action;
        }
    }
    return nullptr;
}
#endif

// Answers 404 after the checks in a build without the simulated gate.
esp_err_t handle_demo(httpd_req_t *req)
{
    if (!request_allowed(req)) {
        return ESP_OK;
    }
#if CONFIG_GATE_DEMO
    if (const demo_action *const action = find_demo_action(req->uri); action != nullptr) {
        action->run();
        ESP_LOGI(TAG, "demo: %s", action->name);
        return send_ok(req);
    }
#endif
    return send_error(req, HTTPD_404, "Нет такого действия");
}

}  // namespace

esp_err_t web_ui_start()
{
    if (page_off) {
        ESP_LOGE(TAG, "no page password configured, the page stays off");
        return ESP_OK;
    }
    if (!build_expected_auth()) {
        ESP_LOGE(TAG, "page password is too long, the page stays off");
        return ESP_ERR_INVALID_SIZE;
    }

    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.task_priority = server_priority;
    config.stack_size = server_stack_bytes;
    config.max_open_sockets = server_max_sockets;
    config.lru_purge_enable = true;
    config.recv_wait_timeout = server_recv_timeout_s;
    config.uri_match_fn = httpd_uri_match_wildcard;

    httpd_handle_t server = nullptr;
    const esp_err_t err = httpd_start(&server, &config);
    if (err != ESP_OK) {
        return err;
    }
    const std::array<httpd_uri_t, 6> routes{{
        {.uri = "/", .method = HTTP_GET, .handler = handle_page, .user_ctx = nullptr},
        {.uri = "/api/status", .method = HTTP_GET, .handler = handle_status, .user_ctx = nullptr},
        {.uri = "/api/settings", .method = HTTP_GET, .handler = handle_settings_get, .user_ctx = nullptr},
        {.uri = "/api/settings", .method = HTTP_POST, .handler = handle_settings_post, .user_ctx = nullptr},
        {.uri = "/api/log", .method = HTTP_GET, .handler = handle_log, .user_ctx = nullptr},
        {.uri = "/api/demo/*", .method = HTTP_POST, .handler = handle_demo, .user_ctx = nullptr},
    }};
    for (const httpd_uri_t &route : routes) {
        const esp_err_t route_err = httpd_register_uri_handler(server, &route);
        if (route_err != ESP_OK) {
            // No half-registered page: stop the server, the gate goes on without it.
            httpd_stop(server);
            return route_err;
        }
    }
    ESP_LOGI(TAG, "device page started");
    return ESP_OK;
}
