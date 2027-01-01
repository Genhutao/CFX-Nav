// Example of an XZ game world. Convert the engine's transform to grid
// coordinates before passing it to this function. No engine headers needed.
#include "cfx_nav.h"
#include "heading_cache.hpp"
#include <array>
#include <cmath>
#include <cstdio>
#include <memory>

struct WorldPoint { float x, z; };
struct Level {
    uint32_t width,height;
    float originX,originZ,cellSize;

    uint32_t cell(WorldPoint p) const {
        const float x=(p.x-originX)/cellSize, y=(p.z-originZ)/cellSize;
        if (!(x>=0 && y>=0 && x<width && y<height)) return CFX_NAV_NONE;
        return uint32_t(y)*width+uint32_t(x);
    }
    WorldPoint center(uint32_t v) const {
        return {originX+(v%width+.5f)*cellSize, originZ+(v/width+.5f)*cellSize};
    }
};
int main() {
    const Level level{40,24,-10.f,-6.f,.5f};
    std::unique_ptr<cfx_nav,decltype(&cfx_nav_destroy)> grid(
        cfx_nav_create(level.width,level.height,0,0),&cfx_nav_destroy);
    std::array<uint8_t,40*24> obstacles{};
    const uint32_t goal=level.cell({9.f,4.f});
    if (!grid || cfx_nav_build(grid.get(),obstacles.data(),0,&goal,1)) return 1;
    const std::array<WorldPoint,3> actors={{{0,0},{-1,2},{9,4}}};
    std::array<uint32_t,3> cells;
    std::array<cfx_nav_point,3> directions;
    for (size_t i=0;i<actors.size();++i) cells[i]=level.cell(actors[i]);
    if (cfx_nav_directions(grid.get(),cells.data(),3,directions.data())) return 2;
    for (size_t i=0;i<cells.size();++i) {
        auto v=cfx_nav_next(grid.get(),cells[i]);
        if (v==CFX_NAV_NONE) return 3;
        // A game can pass a desired velocity and the next tile center to
        // its local avoidance controller. Movement and collisions stay local.
        const auto target=level.center(v);
        auto d=directions[i];
        std::printf("Target (%.2f, %.2f), heading (%.2f, %.2f)\n",target.x,target.z,d.x,d.y);
        if (std::fabs(std::hypot(d.x,d.y)-(v==cells[i]?0.f:1.f))>1.e-5f) return 4;
    }

    // Optional for games which already track which slots entered a new cell.
    cfx_example::HeadingCache cache(grid.get(),3);
    cfx_example::CodeCache packed(grid.get(),3);
    auto sameAsFull = [&] {
        if (cfx_nav_directions(grid.get(),cells.data(),3,directions.data())) return false;
        const auto* codes=cfx_nav_direction_map(grid.get());
        for (size_t i=0;i<cells.size();++i) {
            auto d=cache.headings()[i];
            if (d.x!=directions[i].x || d.y!=directions[i].y) return false;
            if (packed.codes()[i]!=(cells[i]==CFX_NAV_NONE ? 4 : codes[cells[i]])) return false;
        }
        return true;
    };
    if (cache.update(cells.data(),nullptr,0) || packed.update(cells.data(),nullptr,0) || !sameAsFull()) return 5;
    cells[1]=CFX_NAV_NONE; // slot was freed, stop steering it
    const uint32_t changed[]={1,1}, invalid[]={1,3};
    cfx_nav_move move{1,cells[1]};
    if (cache.update(cells.data(),invalid,2)!=CFX_NAV_INVALID ||
        cache.update(cells.data(),changed,2) || packed.update(cells.data(),&move,1) || !sameAsFull()) return 6;
    cells[1]=0;
    move.cell=cells[1];
    if (cache.update_moves(cells.data(),&move,1) || packed.update(cells.data(),&move,1) || !sameAsFull()) return 7;
    // Old directions stay valid until the new field commits.
    const uint32_t newGoal=0;
    if (cfx_nav_begin_update(grid.get(),nullptr,0,&newGoal,1)) return 8;
    int status;
    do {
        status=cfx_nav_pump(grid.get(),96);
        if (cache.update(cells.data(),nullptr,0) || packed.update(cells.data(),nullptr,0) || !sameAsFull()) return 9;
    } while (status==CFX_NAV_MORE);
    if (status!=CFX_NAV_OK || cfx_nav_next(grid.get(),newGoal)!=newGoal) return 10;
    cells[2]=newGoal;
    cache.invalidate();
    packed.invalidate();
    if (cache.update(cells.data(),nullptr,0) || packed.update(cells.data(),nullptr,0) || !sameAsFull()) return 11;
    std::puts("PASS cached headings, slot reuse, staged map swap and full refresh");
}
