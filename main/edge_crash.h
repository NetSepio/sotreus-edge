// The crash report of the last crash: ESP-IDF writes it to the "coredump" partition.
// It holds the stack of every task, so it can contain message text and keys. It is
// only handed out to a logged-in or paired client, and stays until it is deleted or
// the next crash replaces it.
#pragma once

#include <stdbool.h>
#include <stddef.h>

#include "cJSON.h"
#include "esp_err.h"

/** Looks for a report once at boot (checks its checksum). */
void edge_crash_init(void);
bool edge_crash_present(void);
size_t edge_crash_size(void);
/** Reason, task, code addresses and firmware of the crash. NULL when there is none. Caller deletes. */
cJSON *edge_crash_json(void);
esp_err_t edge_crash_read(size_t off, void *out, size_t len);
esp_err_t edge_crash_erase(void);
