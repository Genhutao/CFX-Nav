#include <cfx_nav.h>

int main(void) {
    const uint8_t tiles[] = {0, 0, 0};
    const uint32_t goal = 2;
    uint32_t cells[] = {0, 1, 2};
    if (cfx_nav_version() != CFX_NAV_VERSION) return 1;
    cfx_nav* nav = cfx_nav_create(3, 1, 0, 0);
    if (!nav) return 2;
    int failed = cfx_nav_build(nav, tiles, 0, &goal, 1) ||
                 cfx_nav_next_batch(nav, cells, 3, cells) ||
                 cells[0] != 1 || cells[1] != 2 || cells[2] != 2;
    cfx_nav_destroy(nav);
    return failed;
}
