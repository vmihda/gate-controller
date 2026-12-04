/* Console commands on UART0: status, times, autoclose, variant, stop, power, fault. */
#include <inttypes.h>
#include <stdio.h>
#include <string.h>

#include "esp_check.h"
#include "esp_console.h"

#include "emu_board.h"

static const char *const k_fault_names[] = {
    [LG_REED_OK] = "none",
    [LG_REED_BOTH_CLOSED] = "both",
    [LG_REED_CLOSED_STUCK] = "closed-stuck",
    [LG_REED_CLOSED_CUT] = "closed-cut",
    [LG_REED_OPEN_CUT] = "open-cut",
};

static const char *on_off(bool value)
{
    return value ? "on" : "off";
}

static int cmd_status(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    emu_status_t s;
    emu_model_status(&s);
    printf("power=%s moving=%d position_permille=%" PRId32 " reed_closed=%d reed_open=%d stop=%s photocell_blocked=%d"
           " fault=%s\n",
           on_off(s.powered), s.moving, s.position_permille, s.reed_closed, s.reed_open, on_off(s.stop_active),
           s.photocell_blocked, k_fault_names[s.reed_fault]);
    printf("sbs_closures=%" PRIu32 " sbs_edges=%" PRIu32 " sbs_glitches=%" PRIu32 " last_sbs_closure_ms=%" PRIu32
           " longest_sbs_closure_ms=%" PRIu32 " closure_over_1500ms=%d pulses_while_moving=%" PRIu32
           " dropped_prints=%" PRIu32 "\n",
           s.closures, s.sbs_edges, s.glitch_count, s.last_closure_ms, s.longest_closure_ms, s.closure_over_1500,
           s.pulses_while_moving, s.dropped_prints);
    return 0;
}

/* Parses into a copy and applies it only when the drive stands, so a bad argument or a moving drive changes nothing. */
static int apply_parsed(bool parsed, const lg_sim_config_t *cfg)
{
    if (!parsed) {
        printf("error: bad argument\n");
        return 1;
    }
    if (!emu_model_apply_config(cfg)) {
        printf("error: the drive is moving, wait until it stands\n");
        return 1;
    }
    return 0;
}

static int cmd_times(int argc, char **argv)
{
    if (argc != 4) {
        printf("usage: times <open s %u..%u> <close s %u..%u> <delay s 0..%u>\n", EMU_TRAVEL_MIN_S, EMU_TRAVEL_MAX_S,
               EMU_TRAVEL_MIN_S, EMU_TRAVEL_MAX_S, EMU_DELAY_MAX_S);
        return 1;
    }
    lg_sim_config_t cfg;
    emu_model_get_config(&cfg);
    return apply_parsed(emu_parse_times(argv[1], argv[2], argv[3], &cfg), &cfg);
}

static int cmd_autoclose(int argc, char **argv)
{
    if (argc != 2) {
        printf("usage: autoclose <pause s 0..%u, 0 = off>\n", EMU_AUTOCLOSE_MAX_S);
        return 1;
    }
    lg_sim_config_t cfg;
    emu_model_get_config(&cfg);
    return apply_parsed(emu_parse_autoclose(argv[1], &cfg), &cfg);
}

static int cmd_variant(int argc, char **argv)
{
    if (argc != 3) {
        printf("usage: variant <name> <value>\n"
               "  delay_pulse ignored|stops|next_step\n"
               "  pause_pulse closes|restarts_pause|stops\n"
               "  power_up opens|closes\n"
               "  homing same|slow|shifted\n"
               "  after_open_stop closes|opens\n"
               "  photocell_start refused|then_reverse\n"
               "  delay_before_reverse on|off\n");
        return 1;
    }
    lg_sim_config_t cfg;
    emu_model_get_config(&cfg);
    return apply_parsed(emu_parse_variant(argv[1], argv[2], &cfg), &cfg);
}

static int parse_on_off(int argc, char **argv, const char *usage, bool *out)
{
    if (argc == 2 && strcmp(argv[1], "on") == 0) {
        *out = true;
        return 0;
    }
    if (argc == 2 && strcmp(argv[1], "off") == 0) {
        *out = false;
        return 0;
    }
    printf("usage: %s\n", usage);
    return 1;
}

static int cmd_stop(int argc, char **argv)
{
    bool active = false;
    if (parse_on_off(argc, argv, "stop on|off  (on = the STOP input S is triggered)", &active) != 0) {
        return 1;
    }
    emu_model_set_stop(active);
    return 0;
}

static int cmd_power(int argc, char **argv)
{
    bool on = false;
    if (parse_on_off(argc, argv, "power on|off  (mains power of the drive)", &on) != 0) {
        return 1;
    }
    emu_model_set_power(on);
    return 0;
}

static int cmd_fault(int argc, char **argv)
{
    lg_reed_fault_t fault = LG_REED_OK;
    if (argc != 2 || !emu_parse_reed_fault(argv[1], &fault)) {
        printf("usage: fault none|both|closed-stuck|closed-cut|open-cut\n");
        return 1;
    }
    emu_model_set_reed_fault(fault);
    return 0;
}

void emu_console_start(void)
{
    esp_console_repl_t *repl = NULL;
    esp_console_repl_config_t repl_config = ESP_CONSOLE_REPL_CONFIG_DEFAULT();
    repl_config.prompt = "emu>";
    esp_console_dev_uart_config_t uart_config = ESP_CONSOLE_DEV_UART_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_console_new_repl_uart(&uart_config, &repl_config, &repl));

    const esp_console_cmd_t commands[] = {
        {.command = "status", .help = "Show the drive state and the SBS closure counters", .func = cmd_status},
        {.command = "times", .help = "Set the open and close times and the pre-move delay, seconds", .func = cmd_times},
        {.command = "autoclose", .help = "Set the auto-close pause, seconds, 0 = off", .func = cmd_autoclose},
        {.command = "variant", .help = "Choose how the drive behaves where the manual is silent", .func = cmd_variant},
        {.command = "stop", .help = "Trigger or release the STOP input S", .func = cmd_stop},
        {.command = "power", .help = "Switch the mains power of the drive", .func = cmd_power},
        {.command = "fault", .help = "Inject a reed switch line fault", .func = cmd_fault},
    };
    for (size_t i = 0; i < sizeof(commands) / sizeof(commands[0]); i++) {
        ESP_ERROR_CHECK(esp_console_cmd_register(&commands[i]));
    }
    ESP_ERROR_CHECK(esp_console_start_repl(repl));
}
