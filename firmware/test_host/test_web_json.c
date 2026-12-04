// Host tests for web_json: the device page's JSON responses built into a caller buffer of at most
// WEB_JSON_BYTES. Every response must be valid JSON and must fit with the longest values.
#include <ctype.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "event_log.h"
#include "gate_controller.h"
#include "gate_settings.h"
#include "gate_status.h"
#include "minitest.h"
#include "web_json.h"

/* ---- A strict JSON checker: RFC 8259 grammar, no control characters inside strings. ---- */

typedef struct {
    const char *p;
    int depth;
} json_cur_t;

static bool json_value(json_cur_t *c);

static void json_ws(json_cur_t *c)
{
    while (*c->p == ' ' || *c->p == '\t' || *c->p == '\n' || *c->p == '\r') {
        c->p++;
    }
}

static bool json_string(json_cur_t *c)
{
    if (*c->p != '"') {
        return false;
    }
    c->p++;
    while (*c->p != '"') {
        const unsigned char ch = (unsigned char)*c->p;
        if (ch < 0x20u || ch == 0u) {
            return false;
        }
        if (ch == '\\') {
            c->p++;
            if (strchr("\"\\/bfnrt", *c->p) != NULL && *c->p != '\0') {
                c->p++;
            } else if (*c->p == 'u') {
                c->p++;
                for (int i = 0; i < 4; i++) {
                    if (!isxdigit((unsigned char)*c->p)) {
                        return false;
                    }
                    c->p++;
                }
            } else {
                return false;
            }
        } else {
            c->p++;
        }
    }
    c->p++;
    return true;
}

static bool json_number(json_cur_t *c)
{
    if (*c->p == '-') {
        c->p++;
    }
    if (*c->p == '0') {
        c->p++;
    } else if (*c->p >= '1' && *c->p <= '9') {
        while (isdigit((unsigned char)*c->p)) {
            c->p++;
        }
    } else {
        return false;
    }
    return true;  // the responses carry integers only
}

static bool json_literal(json_cur_t *c, const char *word)
{
    const size_t n = strlen(word);
    if (strncmp(c->p, word, n) != 0) {
        return false;
    }
    c->p += n;
    return true;
}

static bool json_container(json_cur_t *c, char close, bool object)
{
    c->p++;
    json_ws(c);
    if (*c->p == close) {
        c->p++;
        return true;
    }
    for (;;) {
        json_ws(c);
        if (object) {
            if (!json_string(c)) {
                return false;
            }
            json_ws(c);
            if (*c->p != ':') {
                return false;
            }
            c->p++;
        }
        if (!json_value(c)) {
            return false;
        }
        json_ws(c);
        if (*c->p == ',') {
            c->p++;
            continue;
        }
        if (*c->p == close) {
            c->p++;
            return true;
        }
        return false;
    }
}

static bool json_value(json_cur_t *c)
{
    if (++c->depth > 16) {
        return false;
    }
    json_ws(c);
    bool ok = false;
    switch (*c->p) {
    case '{': ok = json_container(c, '}', true); break;
    case '[': ok = json_container(c, ']', false); break;
    case '"': ok = json_string(c); break;
    case 't': ok = json_literal(c, "true"); break;
    case 'f': ok = json_literal(c, "false"); break;
    case 'n': ok = json_literal(c, "null"); break;
    default: ok = json_number(c); break;
    }
    c->depth--;
    return ok;
}

static bool is_valid_json(const char *text)
{
    json_cur_t c = {.p = text, .depth = 0};
    if (!json_value(&c)) {
        return false;
    }
    json_ws(&c);
    return *c.p == '\0';
}

static void test_the_json_checker_itself(void)
{
    CHECK(is_valid_json("{\"a\":[1,-2,true,null],\"b\":\"x\\\"y\\u00e9\"}"));
    CHECK(!is_valid_json("{\"a\":1,}"));
    CHECK(!is_valid_json("{\"a\":\"x\ny\"}"));
    CHECK(!is_valid_json("{\"a\":\"x\"y\"}"));
    CHECK(!is_valid_json("{\"a\":01}"));
    CHECK(!is_valid_json("[1,2"));
    CHECK(!is_valid_json("{\"a\":1} x"));
}

/* ---- Fixtures. ---- */

static web_gate_t typical_gate(void)
{
    return (web_gate_t){
        .status = {.state = GATE_STATE_CLOSED, .busy = false, .error = GATE_ERR_NONE, .target = GATE_TARGET_NONE},
        .settled = true,
        .closed = {.raw = true, .known = true, .active = true, .glitches_per_min = 0},
        .open = {.raw = false, .known = true, .active = false, .glitches_per_min = 2},
        .open_travel_ms = 31200u,
        .close_travel_ms = 29800u,
        .depart_ms = 1500u,
    };
}

static web_device_t typical_device(void)
{
    return (web_device_t){
        .uptime_s = 3600u,
        .boots = 4u,
        .min_free_heap = 51234u,
        .server_stack_free = 3000u,
        .reset_reason = 1,
        .has_rssi = true,
        .rssi_dbm = -62,
        .version = "1.2.3",
    };
}

static web_gate_t longest_gate(void)
{
    return (web_gate_t){
        .status = {.state = GATE_STATE_OPENING, .busy = true, .error = GATE_ERR_WRONG_DIRECTION, .target = GATE_TARGET_CLOSED},
        .settled = true,
        .closed = {.raw = true, .known = true, .active = true, .glitches_per_min = UINT16_MAX},
        .open = {.raw = true, .known = true, .active = true, .glitches_per_min = UINT16_MAX},
        .open_travel_ms = UINT32_MAX,
        .close_travel_ms = UINT32_MAX,
        .depart_ms = UINT32_MAX,
    };
}

static web_device_t longest_device(const char *version)
{
    return (web_device_t){
        .uptime_s = UINT32_MAX,
        .boots = UINT32_MAX,
        .min_free_heap = UINT32_MAX,
        .server_stack_free = UINT32_MAX,
        .reset_reason = INT32_MIN,
        .has_rssi = true,
        .rssi_dbm = -128,
        .version = version,
    };
}

static void test_status_exact_text(void)
{
    const web_gate_t g = typical_gate();
    const web_device_t d = typical_device();
    char buf[WEB_JSON_BYTES];
    const int n = web_json_status(&g, &d, NULL, buf, sizeof buf);
    const char *expected =
        "{\"state\":\"CLOSED\",\"settled\":true,\"busy\":false,\"target\":\"NONE\",\"error\":\"NONE\","
        "\"home\":{\"position\":\"CLOSED\",\"motion\":\"NONE\",\"fault\":false},"
        "\"reeds\":{\"closed\":{\"raw\":true,\"known\":true,\"level\":true,\"glitches\":0},"
        "\"open\":{\"raw\":false,\"known\":true,\"level\":false,\"glitches\":2}},"
        "\"measured\":{\"open_ms\":31200,\"close_ms\":29800,\"depart_ms\":1500},"
        "\"uptime_s\":3600,\"boots\":4,\"reset\":1,\"version\":\"1.2.3\",\"rssi\":-62,"
        "\"heap_min\":51234,\"stack_free\":3000,\"demo\":null}";
    CHECK(n == (int)strlen(expected));
    CHECK(strcmp(buf, expected) == 0);
    CHECK(is_valid_json(buf));
}

static void test_status_without_rssi_is_null_and_with_demo_is_an_object(void)
{
    const web_gate_t g = typical_gate();
    web_device_t d = typical_device();
    d.has_rssi = false;
    d.rssi_dbm = -50;  // must not leak into the output
    const web_demo_t demo = {.photocell = true, .stop_input = false, .reed_fault = 3u};
    char buf[WEB_JSON_BYTES];
    CHECK(web_json_status(&g, &d, &demo, buf, sizeof buf) > 0);
    CHECK(strstr(buf, "\"rssi\":null,") != NULL);
    CHECK(strstr(buf, "\"demo\":{\"photocell\":true,\"stop_input\":false,\"reed_fault\":3}}") != NULL);
    CHECK(is_valid_json(buf));
}

static void test_status_shows_the_home_view_of_the_status(void)
{
    web_gate_t g = typical_gate();
    const web_device_t d = typical_device();
    char buf[WEB_JSON_BYTES];

    g.status.state = GATE_STATE_FAULT;
    CHECK(web_json_status(&g, &d, NULL, buf, sizeof buf) > 0);
    CHECK(strstr(buf, "\"home\":{\"position\":\"UNKNOWN\",\"motion\":\"NONE\",\"fault\":true}") != NULL);

    g.status.state = GATE_STATE_PARTIAL;
    CHECK(web_json_status(&g, &d, NULL, buf, sizeof buf) > 0);
    CHECK(strstr(buf, "\"home\":{\"position\":\"PARTIAL\"") != NULL);

    g.status.state = GATE_STATE_CLOSING;
    CHECK(web_json_status(&g, &d, NULL, buf, sizeof buf) > 0);
    CHECK(strstr(buf, "\"motion\":\"CLOSING\"") != NULL);
}

static void test_version_is_escaped(void)
{
    const web_gate_t g = typical_gate();
    web_device_t d = typical_device();
    char buf[WEB_JSON_BYTES];

    d.version = "a\"b\\c\n\t\x01\x7f\xc3\xa9";
    CHECK(web_json_status(&g, &d, NULL, buf, sizeof buf) > 0);
    CHECK(strstr(buf, "\"version\":\"a\\\"b\\\\c\\u000a\\u0009\\u0001\\u007f\\u00c3\\u00a9\",") != NULL);
    CHECK(is_valid_json(buf));

    d.version = NULL;
    CHECK(web_json_status(&g, &d, NULL, buf, sizeof buf) > 0);
    CHECK(strstr(buf, "\"version\":\"\",") != NULL);
    CHECK(is_valid_json(buf));

    // A version longer than the 31 characters of an ESP-IDF app description is cut, never overflowed.
    d.version = "0123456789012345678901234567890123456789";
    CHECK(web_json_status(&g, &d, NULL, buf, sizeof buf) > 0);
    CHECK(strstr(buf, "\"version\":\"0123456789012345678901234567890\",") != NULL);
}

static void test_status_with_longest_values_fits_1024(void)
{
    const web_gate_t g = longest_gate();
    const web_demo_t demo = {.photocell = true, .stop_input = true, .reed_fault = UINT8_MAX};
    char buf[WEB_JSON_BYTES];

    // 31 characters, all of them escaped to two bytes.
    char quotes[32];
    memset(quotes, '"', 31);
    quotes[31] = '\0';
    const web_device_t d = longest_device(quotes);
    const int n = web_json_status(&g, &d, &demo, buf, sizeof buf);
    CHECK(n > 0);
    CHECK(n < (int)WEB_JSON_BYTES);
    CHECK((size_t)n == strlen(buf));
    CHECK(is_valid_json(buf));
    printf("longest status response: %d bytes\n", n);

    // 31 control characters, each escaped to six bytes: the worst case of the escaping.
    char ctrl[32];
    memset(ctrl, 0x01, 31);
    ctrl[31] = '\0';
    const web_device_t dc = longest_device(ctrl);
    const int nc = web_json_status(&g, &dc, &demo, buf, sizeof buf);
    CHECK(nc > 0);
    CHECK(nc < (int)WEB_JSON_BYTES);
    CHECK(is_valid_json(buf));
    printf("longest status response with a version of control characters: %d bytes\n", nc);
}

// Every state, error and target with the largest numbers: all of them fit and are valid.
static void test_status_fits_for_every_state_error_and_target(void)
{
    const web_demo_t demo = {.photocell = true, .stop_input = true, .reed_fault = UINT8_MAX};
    const web_device_t d = longest_device("0123456789012345678901234567890");
    char buf[WEB_JSON_BYTES];
    int worst = 0;
    for (int s = GATE_STATE_UNKNOWN; s <= GATE_STATE_FAULT; s++) {
        for (int e = GATE_ERR_NONE; e <= GATE_ERR_SENSOR_FAULT; e++) {
            for (int t = GATE_TARGET_NONE; t <= GATE_TARGET_CLOSED; t++) {
                for (int flags = 0; flags < 4; flags++) {
                    web_gate_t g = longest_gate();
                    g.status.state = (gate_state_t)s;
                    g.status.error = (gate_error_t)e;
                    g.status.target = (gate_target_t)t;
                    g.status.busy = (flags & 1) != 0;
                    g.settled = (flags & 2) != 0;
                    const int n = web_json_status(&g, &d, &demo, buf, sizeof buf);
                    CHECK(n > 0);
                    CHECK(is_valid_json(buf));
                    if (n > worst) {
                        worst = n;
                    }
                }
            }
        }
    }
    CHECK(worst < (int)WEB_JSON_BYTES);
}

static void test_settings_exact_text(void)
{
    gate_settings_t cur = {.open_s = 20u, .close_s = 25u, .delay_s = 3u};
    gate_settings_t def;
    gate_settings_defaults(&def);
    char buf[WEB_JSON_BYTES];
    const int n = web_json_settings(&cur, &def, buf, sizeof buf);

    char expected[WEB_JSON_BYTES];
    snprintf(expected, sizeof expected,
             "{\"open_s\":20,\"close_s\":25,\"delay_s\":3,\"window_ms\":%u,\"confirm_ms\":%u,"
             "\"max_wait_ms\":%u,\"max_command_ms\":%u,\"defaults\":{\"open_s\":30,\"close_s\":30,\"delay_s\":10}}",
             (unsigned)gate_settings_window_ms(&cur), (unsigned)gate_settings_confirm_ms(&cur),
             (unsigned)gate_settings_max_wait_ms(&cur), (unsigned)gate_settings_max_command_ms(&cur));
    CHECK(n == (int)strlen(expected));
    CHECK(strcmp(buf, expected) == 0);
    CHECK(is_valid_json(buf));
}

static void test_settings_at_largest_values_fits_1024(void)
{
    char buf[WEB_JSON_BYTES];
    gate_settings_t def;
    gate_settings_defaults(&def);

    // The largest valid settings.
    gate_settings_t big = {.open_s = GATE_TRAVEL_MAX_S, .close_s = GATE_TRAVEL_MAX_S, .delay_s = GATE_DELAY_MAX_S};
    int n = web_json_settings(&big, &def, buf, sizeof buf);
    CHECK(n > 0);
    CHECK(n < (int)WEB_JSON_BYTES);
    CHECK(is_valid_json(buf));
    printf("longest settings response: %d bytes\n", n);

    // Even fields far outside the range (a damaged copy) cannot make the response longer than the buffer.
    gate_settings_t huge = {.open_s = UINT16_MAX, .close_s = UINT16_MAX, .delay_s = UINT16_MAX};
    gate_settings_t huge_defaults = huge;
    n = web_json_settings(&huge, &huge_defaults, buf, sizeof buf);
    CHECK(n > 0);
    CHECK(n < (int)WEB_JSON_BYTES);
    CHECK(is_valid_json(buf));
}

static void test_log_exact_text(void)
{
    const event_rec_t items[2] = {
        {.at_ms = 10u, .kind = EVENT_BOOT, .data = 0},
        {.at_ms = 20u, .kind = EVENT_REED_CLOSED, .data = -1},
    };
    char buf[WEB_JSON_BYTES];
    const int n = web_json_log(items, 2u, 0u, 2u, buf, sizeof buf);
    const char *expected = "{\"first\":0,\"next\":2,\"items\":[[10,1,0],[20,2,-1]]}";
    CHECK(n == (int)strlen(expected));
    CHECK(strcmp(buf, expected) == 0);
}

static void test_log_without_items(void)
{
    char buf[WEB_JSON_BYTES];
    const int n = web_json_log(NULL, 0u, 7u, 7u, buf, sizeof buf);
    CHECK(n > 0);
    CHECK(strcmp(buf, "{\"first\":7,\"next\":7,\"items\":[]}") == 0);
    CHECK(is_valid_json(buf));
}

static void test_log_of_20_largest_records_fits_1024(void)
{
    event_rec_t items[WEB_LOG_MAX_ITEMS];
    for (size_t i = 0; i < WEB_LOG_MAX_ITEMS; i++) {
        items[i] = (event_rec_t){.at_ms = UINT32_MAX, .kind = UINT8_MAX, .data = INT32_MIN};
    }
    char buf[WEB_JSON_BYTES];
    const int n = web_json_log(items, WEB_LOG_MAX_ITEMS, UINT32_MAX, UINT32_MAX, buf, sizeof buf);
    CHECK(n > 0);
    CHECK(n < (int)WEB_JSON_BYTES);
    CHECK(is_valid_json(buf));
    CHECK(strstr(buf, "[4294967295,255,-2147483648],[4294967295,255,-2147483648]") != NULL);
    printf("longest log response: %d bytes\n", n);
}

static void test_log_refuses_more_than_the_item_limit(void)
{
    event_rec_t items[WEB_LOG_MAX_ITEMS + 1u] = {{0}};
    char buf[WEB_JSON_BYTES];
    CHECK(web_json_log(items, WEB_LOG_MAX_ITEMS + 1u, 0u, 21u, buf, sizeof buf) == -1);
    CHECK(web_json_log(NULL, 1u, 0u, 1u, buf, sizeof buf) == -1);
}

// With the buffer one byte short of what the response needs, the builder says so and leaves an empty string.
static void check_short_buffer(int needed, int (*build)(char *buf, size_t cap, const void *ctx), const void *ctx)
{
    char buf[WEB_JSON_BYTES];
    memset(buf, 'x', sizeof buf);
    CHECK(build(buf, (size_t)needed, ctx) == -1);  // needs needed + 1 with the NUL
    CHECK(buf[0] == '\0');
    CHECK(memchr(buf, '\0', (size_t)needed) != NULL);

    memset(buf, 'x', sizeof buf);
    CHECK(build(buf, (size_t)needed + 1u, ctx) == needed);
    CHECK(buf[needed] == '\0');

    // A buffer of zero bytes is never touched.
    memset(buf, 'x', sizeof buf);
    CHECK(build(buf, 0u, ctx) == -1);
    CHECK(buf[0] == 'x');
    // A buffer of one byte holds the empty string at most.
    CHECK(build(buf, 1u, ctx) == -1);
    CHECK(buf[0] == '\0');
}

typedef struct {
    web_gate_t g;
    web_device_t d;
    web_demo_t demo;
    gate_settings_t cur, def;
    event_rec_t items[3];
} builders_ctx_t;

static int build_status(char *buf, size_t cap, const void *ctx)
{
    const builders_ctx_t *c = ctx;
    return web_json_status(&c->g, &c->d, &c->demo, buf, cap);
}

static int build_settings(char *buf, size_t cap, const void *ctx)
{
    const builders_ctx_t *c = ctx;
    return web_json_settings(&c->cur, &c->def, buf, cap);
}

static int build_log(char *buf, size_t cap, const void *ctx)
{
    const builders_ctx_t *c = ctx;
    return web_json_log(c->items, 3u, 4u, 7u, buf, cap);
}

static void test_each_builder_refuses_a_short_buffer(void)
{
    builders_ctx_t c = {
        .g = typical_gate(),
        .d = typical_device(),
        .demo = {.photocell = true, .stop_input = false, .reed_fault = 2u},
        .cur = {.open_s = 20u, .close_s = 25u, .delay_s = 3u},
        .items = {{.at_ms = 1u, .kind = 1u, .data = 2}, {.at_ms = 3u, .kind = 4u, .data = -5}, {.at_ms = 6u, .kind = 7u, .data = 8}},
    };
    gate_settings_defaults(&c.def);

    char buf[WEB_JSON_BYTES];
    int needed = build_status(buf, sizeof buf, &c);
    CHECK(needed > 0);
    check_short_buffer(needed, build_status, &c);

    needed = build_settings(buf, sizeof buf, &c);
    CHECK(needed > 0);
    check_short_buffer(needed, build_settings, &c);

    needed = build_log(buf, sizeof buf, &c);
    CHECK(needed > 0);
    check_short_buffer(needed, build_log, &c);
}

static void test_parse_from_valid_missing_garbage_overflow(void)
{
    CHECK(web_json_parse_from("from=5") == 5u);
    CHECK(web_json_parse_from("") == 0u);
    CHECK(web_json_parse_from(NULL) == 0u);
    CHECK(web_json_parse_from("from=abc") == 0u);
    CHECK(web_json_parse_from("from=99999999999") == 0u);
}

static void test_parse_from_edges(void)
{
    CHECK(web_json_parse_from("from=4294967295") == 4294967295u);
    CHECK(web_json_parse_from("from=4294967296") == 0u);
    CHECK(web_json_parse_from("from=0") == 0u);
    CHECK(web_json_parse_from("from=") == 0u);
    CHECK(web_json_parse_from("from=5x") == 0u);
    CHECK(web_json_parse_from("from=-1") == 0u);
    CHECK(web_json_parse_from("from= 5") == 0u);
    CHECK(web_json_parse_from("from=+5") == 0u);
    CHECK(web_json_parse_from("from=007") == 7u);
    CHECK(web_json_parse_from("from=000000000000000000000012") == 12u);
    CHECK(web_json_parse_from("x=1&from=42") == 42u);
    CHECK(web_json_parse_from("from=42&x=1") == 42u);
    CHECK(web_json_parse_from("xfrom=5") == 0u);
    CHECK(web_json_parse_from("from=5=6") == 0u);
    CHECK(web_json_parse_from("other=5") == 0u);
}

int main(void)
{
    RUN_TEST(test_the_json_checker_itself);
    RUN_TEST(test_status_exact_text);
    RUN_TEST(test_status_without_rssi_is_null_and_with_demo_is_an_object);
    RUN_TEST(test_status_shows_the_home_view_of_the_status);
    RUN_TEST(test_version_is_escaped);
    RUN_TEST(test_status_with_longest_values_fits_1024);
    RUN_TEST(test_status_fits_for_every_state_error_and_target);
    RUN_TEST(test_settings_exact_text);
    RUN_TEST(test_settings_at_largest_values_fits_1024);
    RUN_TEST(test_log_exact_text);
    RUN_TEST(test_log_without_items);
    RUN_TEST(test_log_of_20_largest_records_fits_1024);
    RUN_TEST(test_log_refuses_more_than_the_item_limit);
    RUN_TEST(test_each_builder_refuses_a_short_buffer);
    RUN_TEST(test_parse_from_valid_missing_garbage_overflow);
    RUN_TEST(test_parse_from_edges);
    return MINITEST_RESULT();
}
