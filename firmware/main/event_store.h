// The device's event log (event_log, EVENT_LOG_CAPACITY records in RAM) behind a lock, shared by every task:
// the gate task, app_main, matter_app (the Wi-Fi events, see matter_app.h), the settings store and the page
// write to it, the page reads it.
#pragma once

#include <cstddef>
#include <cstdint>

#include "event_log.h"

// The data of the events app_main and the settings store write: EVENT_BOOT esp_reset_reason(),
// EVENT_SETTINGS_DEFAULTED 0.
//
// The data of the events the gate task writes:
//   EVENT_REED_CLOSED, EVENT_REED_OPEN  the new filtered level of that reed: 1 magnet near (closed), 0 away;
//                                       also the first known level after the start
//   EVENT_COMMAND                       the command, gate_cmd_t: 0 open, 1 close
//   EVENT_PULSE                         1 a relay pulse started; 0 relay_out refused it (once per run of
//                                       refusals, until the next started pulse or command)
//   EVENT_COMMAND_END                   the command's result, gate_error_t (0 = done)
//   EVENT_FAULT_ENTER, EVENT_FAULT_EXIT 0
//   EVENT_REED_UNSTABLE                 the reed: 0 "closed", 1 "open"
//   EVENT_TRAVEL_OVER_SETTING           the measured travel in ms: positive for an opening, negative for a
//                                       closing

// Any task. The record is stamped with clock_ms() under the lock, so the times follow the sequence numbers.
void event_store_add(event_kind_t kind, int32_t data);

// Any task. As event_log_read: up to `max` records from the sequence number `from` on, oldest first; *first
// and *next (either may be NULL) get the oldest kept and the next sequence number.
size_t event_store_read(uint32_t from, event_rec_t *out, size_t max, uint32_t *first, uint32_t *next);
