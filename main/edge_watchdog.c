#include "edge_watchdog.h"

#include <stdio.h>

#include "esp_system.h"
#include "esp_timer.h"

static const char *const NAMES[EDGE_WATCH_COUNT] = {"mesh", "sensing"};
static volatile uint32_t s_fed[EDGE_WATCH_COUNT];
static volatile bool s_watched[EDGE_WATCH_COUNT];

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

static void check(void *arg)
{
    uint32_t t = now_ms();
    for (int i = 0; i < EDGE_WATCH_COUNT; i++) {
        if (!s_watched[i] || !edge_watchdog_silent(t, s_fed[i])) continue;
        static char why[64];
        snprintf(why, sizeof(why), "the %s task stopped responding", NAMES[i]);
        esp_system_abort(why); /* crash report with every task's stack, then a restart */
    }
}

void edge_watchdog_start(void)
{
    esp_timer_handle_t h;
    esp_timer_create_args_t a = {.callback = check, .name = "watchdog"};
    if (esp_timer_create(&a, &h) == ESP_OK) esp_timer_start_periodic(h, 10 * 1000 * 1000);
}

void edge_watchdog_feed(edge_watched_t who)
{
    s_fed[who] = now_ms();
    s_watched[who] = true;
}

void edge_watchdog_forget(edge_watched_t who)
{
    s_watched[who] = false;
}
