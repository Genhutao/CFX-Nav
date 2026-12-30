// This translation unit lives outside examples/ so the cache header must
// come from the installed cfx::nav include directory.
#include <heading_cache.hpp>
#include <batch_jobs.hpp>
#include <memory>

int main() {
    const uint8_t tiles[] = {0, 0, 0};
    const uint32_t goal = 2, cell = 0;
    std::unique_ptr<cfx_nav, decltype(&cfx_nav_destroy)> nav(
        cfx_nav_create(3, 1, 0, 0), &cfx_nav_destroy);
    if (!nav || cfx_nav_build(nav.get(), tiles, 0, &goal, 1)) return 1;
    cfx_example::CodeCache codes(nav.get(), 1);
    cfx_example::HeadingCache headings(nav.get(), 1);
    auto refresh = [&] {
        return codes.update(&cell, nullptr, 0) == CFX_NAV_OK &&
               headings.update(&cell, nullptr, 0) == CFX_NAV_OK;
    };
    if (!refresh() || codes.codes()[0] != 5 || headings.headings()[0].x != 1) return 2;
    cfx_example::BatchJobs jobs(2, 1);
    uint32_t cells[] = {0, 1, 2};
    if (jobs.next(nav.get(), cells, 3, cells) || cells[0] != 1 || cells[1] != 2 || cells[2] != 2) return 5;
    const cfx_nav_edit wall{1, 1};
    if (cfx_nav_patch(nav.get(), &wall, 1)) return 3;
    if (!refresh() || codes.codes()[0] != 4 || headings.headings()[0].x != 0) return 4;
    return 0;
}
