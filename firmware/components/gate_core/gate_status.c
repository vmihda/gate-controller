#include "gate_status.h"

bool gate_status_publish_due(const gate_status_t *published, const gate_status_t *now, bool command_taken)
{
    return command_taken || published->state != now->state || published->busy != now->busy ||
           published->error != now->error;
}
