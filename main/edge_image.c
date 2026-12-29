#include "edge_image.h"

#include <string.h>

/* Offsets in an ESP32 application image: esp_image_header_t (24 bytes), the first segment's header (8), then
 * esp_app_desc_t (256): magic u32, secure version u32, 8 reserved, version[32], project name[32], ... */
#define CHIP_ID   12
#define DESC      32
#define VERSION   (DESC + 16)
#define PROJECT   (DESC + 48)
#define BOARD     (DESC + 256)

static uint32_t rd32(const uint8_t *p)
{
    return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

const char *edge_image_check(const uint8_t *head, size_t len, uint16_t chip_id, const char *project, const char *hw,
                             char version[33])
{
    version[0] = '\0';
    if (len < EDGE_IMAGE_HEAD || head[0] != 0xe9 || rd32(head + DESC) != 0xabcd5432u) {
        return "this is not an Edge firmware file (use sotreus-edge.bin)";
    }
    if ((head[CHIP_ID] | head[CHIP_ID + 1] << 8) != chip_id) return "this firmware is for a different chip";
    if (strncmp((const char *)head + PROJECT, project, 32) != 0) return "this is firmware for a different device";
    edge_image_board_t b;
    memcpy(&b, head + BOARD, sizeof(b));
    if (b.magic == EDGE_IMAGE_BOARD_MAGIC && strncmp(b.hw, hw, sizeof(b.hw)) != 0) {
        return "this firmware is for a different board";
    }
    memcpy(version, head + VERSION, 32);
    version[32] = '\0';
    return NULL;
}
