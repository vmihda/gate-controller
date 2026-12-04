/* Console command on UART0: status. */
#include <inttypes.h>
#include <stdio.h>

#include "esp_check.h"
#include "esp_console.h"

#include "emu_board.h"

static int cmd_status(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    emu_status_t status;
    emu_model_status(&status);
    printf("last_pp_closure_ms=%" PRIu32 " pp_closures=%" PRIu32 " pp_edges=%" PRIu32 " pp_glitches=%" PRIu32
           " dropped_prints=%" PRIu32 "\n",
           status.last_closure_ms, status.closures, status.pp_edges, status.glitch_count, status.dropped_prints);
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
        {.command = "status", .help = "Show the PP closure counters", .func = cmd_status},
    };
    for (size_t i = 0; i < sizeof(commands) / sizeof(commands[0]); i++) {
        ESP_ERROR_CHECK(esp_console_cmd_register(&commands[i]));
    }
    ESP_ERROR_CHECK(esp_console_start_repl(repl));
}
