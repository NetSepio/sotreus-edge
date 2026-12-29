// Checks the start of an uploaded firmware image before anything is erased: it must
// be this firmware, for this chip and this board. Pure C, host-tested.
#pragma once

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define EDGE_IMAGE_BOARD_MAGIC 0x44524f42u /* "BORD" */

/* Stored right behind the application description, so every image says which board it is for. */
typedef struct {
    uint32_t magic;
    char hw[28];         /* same text as info.hw */
} edge_image_board_t;

/* Bytes needed from the start of the image: image header, segment header, application description, board. */
#define EDGE_IMAGE_HEAD (24 + 8 + 256 + sizeof(edge_image_board_t))

/**
 * NULL when the image may be installed, otherwise why not. `version` gets the image's version. Images from before 0.4
 * do not name a board; they were all built for the Heltec V3 and are accepted there.
 */
const char *edge_image_check(const uint8_t *head, size_t len, uint16_t chip_id, const char *project, const char *hw,
                             char version[33]);

#ifdef __cplusplus
}
#endif
