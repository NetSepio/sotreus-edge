#include "mesh_nodes.h"

uint8_t mesh_node_value(bool has_name, bool has_key)
{
    return has_key ? 2 : has_name ? 1 : 0;
}

bool mesh_node_leaves_first(uint8_t value_a, int64_t heard_a, uint8_t value_b, int64_t heard_b)
{
    if (value_a != value_b) return value_a < value_b;
    return heard_a < heard_b;
}

int64_t mesh_node_restored_rank(const int64_t *heard, const uint32_t *heard_s, size_t n, size_t i)
{
    int64_t newer = 0;
    for (size_t k = 0; k < n; k++) {
        if (k == i) continue;
        if (heard[k] != heard[i]) newer += heard[k] > heard[i];
        else if (heard_s[k] != heard_s[i]) newer += heard_s[k] > heard_s[i];
        else newer += k < i; /* a full tie still gets distinct ranks */
    }
    return -(newer + 1);
}
