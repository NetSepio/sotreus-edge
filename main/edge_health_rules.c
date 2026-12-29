// The pure part of edge_health.h, kept apart for the host tests.
#include <string.h>

#include "edge_health.h"

edge_health_verdict_t edge_health_verdict(uint32_t now, uint32_t before, int64_t uptime_ms)
{
    uint32_t need = before | EDGE_HEALTH_ALWAYS;
    if ((now & need) == need) return uptime_ms >= EDGE_HEALTH_KEEP_MS ? EDGE_HEALTH_KEEP : EDGE_HEALTH_WAIT;
    return uptime_ms >= EDGE_HEALTH_GIVE_UP_MS ? EDGE_HEALTH_GO_BACK : EDGE_HEALTH_WAIT;
}

void edge_health_names(uint32_t mask, char *out, size_t cap)
{
    static const char *const N[] = {"web server", "Bluetooth", "record log", "sensing or mesh", "LoRa radio"};
    if (!cap) return;
    out[0] = '\0';
    for (size_t i = 0; i < sizeof(N) / sizeof(N[0]); i++) {
        if (!(mask & (1u << i))) continue;
        size_t used = strlen(out);
        if (used + strlen(N[i]) + 3 > cap) return;
        if (used) strcat(out, ", ");
        strcat(out, N[i]);
    }
}
