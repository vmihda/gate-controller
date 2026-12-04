#include "sim_console.h"

#include <cstdio>

#include <esp_check.h>
#include <esp_console.h>
#include <esp_system.h>

#include "gate_task.h"

namespace {

const char *const TAG = "sim_console";

// A dropped command prints why and returns non-zero, which the console reports too.
int send_command(gate_cmd_t cmd)
{
    if (gate_task_command(cmd)) {
        return 0;
    }
    if (gate_task_status().state == GATE_STATE_FAULT) {
        std::printf("refused: the reed sensors are in FAULT\n");
    } else {
        std::printf("refused: the gate task did not take the command\n");
    }
    return 1;
}

int command_open(int, char **)
{
    return send_command(GATE_CMD_OPEN);
}

int command_close(int, char **)
{
    return send_command(GATE_CMD_CLOSE);
}

int command_status(int, char **)
{
    sim_console_report(gate_task_status());
    return 0;
}

// "?" until the filter has a level.
const char *filtered_level(const web_reed_t &reed)
{
    if (!reed.known) {
        return "?";
    }
    return reed.active ? "1" : "0";
}

// 1 = magnet near (reed closed). The levels are those of the gate task's last step.
int command_reeds(int, char **)
{
    const web_gate_t page = gate_task_page_snapshot();
    std::printf("reeds: closed raw=%d filtered=%s glitches=%u | open raw=%d filtered=%s glitches=%u | settled=%d\n",
                page.closed.raw ? 1 : 0, filtered_level(page.closed),
                static_cast<unsigned>(page.closed.glitches_per_min), page.open.raw ? 1 : 0,
                filtered_level(page.open), static_cast<unsigned>(page.open.glitches_per_min), page.settled ? 1 : 0);
    return 0;
}

int command_hang(int, char **)
{
    std::printf("hang: relay on, then a watchdog reset is expected within 1.5 s\n");
    gate_task_hang_with_relay_on();
    return 0;
}

// A software reset from the console: the bench checks a reset during motion.
int command_restart(int, char **)
{
    std::printf("restart: software reset now\n");
    esp_restart();
}

struct command_entry {
    const char *name;
    const char *help;
    esp_console_cmd_func_t handler;
};

constexpr command_entry commands[] = {
    {"open", "Open the gate", command_open},
    {"close", "Close the gate", command_close},
    {"status", "Print the gate state, busy flag, last command error and command target", command_status},
    {"reeds", "Print the raw and filtered reed levels (1 = magnet near) and whether the end position settled",
     command_reeds},
    {"hang", "Debug: hang the gate task with the relay on; expect a watchdog reset", command_hang},
    {"restart", "Debug: software reset of the device", command_restart},
};

}  // namespace

void sim_console_report(const gate_status_t &status)
{
    std::printf("gate: state=%s busy=%d error=%s target=%s\n", gate_state_name(status.state), status.busy ? 1 : 0,
                gate_error_name(status.error), gate_target_name(status.target));
}

esp_err_t sim_console_start()
{
    esp_console_repl_t *repl = nullptr;
    esp_console_repl_config_t repl_config = ESP_CONSOLE_REPL_CONFIG_DEFAULT();
    repl_config.prompt = "gate>";
    const esp_console_dev_usb_serial_jtag_config_t device_config = ESP_CONSOLE_DEV_USB_SERIAL_JTAG_CONFIG_DEFAULT();
    ESP_RETURN_ON_ERROR(esp_console_new_repl_usb_serial_jtag(&device_config, &repl_config, &repl), TAG, "REPL");

    for (const command_entry &entry : commands) {
        esp_console_cmd_t command{};
        command.command = entry.name;
        command.help = entry.help;
        command.func = entry.handler;
        ESP_RETURN_ON_ERROR(esp_console_cmd_register(&command), TAG, "register %s", entry.name);
    }
    ESP_RETURN_ON_ERROR(esp_console_register_help_command(), TAG, "help command");
    return esp_console_start_repl(repl);
}
