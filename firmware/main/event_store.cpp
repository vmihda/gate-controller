#include "event_store.h"

#include <freertos/FreeRTOS.h>

#include "clock_ms.h"

namespace {

// A spinlock rather than a mutex: it needs no creation before the first event (app_main writes one early),
// and the work under it is a record copy, at most EVENT_LOG_CAPACITY of them.
portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;

event_log_t s_log = [] {
    event_log_t log{};
    event_log_init(&log);
    return log;
}();

}  // namespace

void event_store_add(event_kind_t kind, int32_t data)
{
    taskENTER_CRITICAL(&s_lock);
    event_log_add(&s_log, clock_ms(), kind, data);
    taskEXIT_CRITICAL(&s_lock);
}

size_t event_store_read(uint32_t from, event_rec_t *out, size_t max, uint32_t *first, uint32_t *next)
{
    taskENTER_CRITICAL(&s_lock);
    const size_t n = event_log_read(&s_log, from, out, max, first, next);
    taskEXIT_CRITICAL(&s_lock);
    return n;
}
