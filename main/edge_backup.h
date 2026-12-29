// Settings backup: everything the owner set, encrypted with their passphrase, as one JSON file.
#pragma once

#include <stdbool.h>

#include "cJSON.h"

#define EDGE_BACKUP_FILE_MAX 20000 /* bytes of a restore request; a full Edge makes about 12000 */

/** The file's text (caller frees). NULL on error, with the reason in `why`. */
char *edge_backup_make(const char *pass, const char **why);
/** Checks the whole file first, then saves it. NULL when done (the caller restarts the Edge), otherwise what is wrong.
 *  Frees nothing of `file`, but wipes its encrypted text to save memory. */
const char *edge_backup_restore(const char *pass, cJSON *file, bool mesh_identity);
