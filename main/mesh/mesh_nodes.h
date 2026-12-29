// Which node leaves the node list when it is full, and how the "last heard"
// order survives a restart. Pure C, host-tested; mesh.c owns the list itself.
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** What losing a node would cost: 0 only a number, 1 a name, 2 a public key (private messages need it). */
uint8_t mesh_node_value(bool has_name, bool has_key);

/** True when node a leaves a full list before node b: the least valuable first, then the longest unheard. */
bool mesh_node_leaves_first(uint8_t value_a, int64_t heard_a, uint8_t value_b, int64_t heard_b);

/**
 * "Last heard" for restored node i of n: -1 for the most recently heard, -n for the oldest. Uptimes start again at
 * every boot and the clock is not set yet when the list is restored, so only the order is kept. Every node heard in
 * this boot has an uptime above 0 and so counts as newer. `heard` holds the saved values: uptimes for nodes heard in
 * the last boot, ranks from this function for the others. `heard_s` (unix seconds, 0 unknown) breaks ties.
 */
int64_t mesh_node_restored_rank(const int64_t *heard, const uint32_t *heard_s, size_t n, size_t i);

#ifdef __cplusplus
}
#endif
