#include "cfx_extents_internal.hpp"
#include <cmath>
#include <algorithm>

extern "C" {

uint8_t cfx_extents_calc_min_clearance(float width, float height) {
  const float minDim = std::min(width, height);
  if (minDim <= 1.0f) return 1;
  if (minDim <= 2.0f) return 2;
  if (minDim <= 3.0f) return 3;
  return 4; // 宽于 3 格的超大型单位，必须在 clearance >= 4 的开阔自由区通行
}

void cfx_extents_enable(void* sim, int enable) {
  if (!sim) return;
  auto& ctx = cfx::extentsContext(sim);
  ctx.enabled = (enable != 0);
}

int cfx_extents_is_enabled(void* sim) {
  if (!sim) return 0;
  return cfx::extentsContext(sim).enabled ? 1 : 0;
}

int cfx_extents_set_agent_size(void* sim, int agentId, float width, float height) {
  if (!sim || agentId < 0) return -1;
  auto& ctx = cfx::extentsContext(sim);
  if (ctx.extents.size() <= size_t(agentId)) {
    try {
      ctx.extents.resize(size_t(agentId) + 1024, {1.0f, 1.0f, 0.7071f, 1});
    } catch (...) {
      return -1;
    }
  }
  cfx_extent_t ext;
  ext.width = std::max(0.2f, width);
  ext.height = std::max(0.2f, height);
  ext.radius = 0.5f * std::sqrt(ext.width * ext.width + ext.height * ext.height);
  ext.minClearance = cfx_extents_calc_min_clearance(ext.width, ext.height);
  ctx.extents[agentId] = ext;
  return 0;
}

int cfx_extents_get_agent_size(void* sim, int agentId, float* outW, float* outH, float* outRadius) {
  if (!sim || agentId < 0) return -1;
  const auto& ctx = cfx::extentsContext(sim);
  if (size_t(agentId) >= ctx.extents.size()) {
    if (outW) *outW = 1.0f;
    if (outH) *outH = 1.0f;
    if (outRadius) *outRadius = 0.7071f;
    return 0;
  }
  const auto& ext = ctx.extents[agentId];
  if (outW) *outW = ext.width;
  if (outH) *outH = ext.height;
  if (outRadius) *outRadius = ext.radius;
  return 0;
}

int cfx_extents_can_pass_cell(void* sim, int agentId, int cellIdx) {
  if (!sim) return 0;
  if (cfx_sim_blocked_at(sim, cellIdx)) return 0; // 物理阻挡（含越界），任何尺寸均不可通行

  const auto& ctx = cfx::extentsContext(sim);
  if (!ctx.enabled) {
    return 1; // 扩展未开启或未配置：默认 1x1 均可通过非墙格
  }

  uint8_t minReq = 1;
  if (agentId >= 0 && size_t(agentId) < ctx.extents.size()) {
    minReq = ctx.extents[agentId].minClearance;
  }

  // O(1) 拓扑通道净空判定：根据已预计算的双趟距离场瞬间得出该尺寸是否能挤过该通道
  const int cellCl = cfx_sim_clearance_at(sim, cellIdx);
  return (cellCl >= minReq) ? 1 : 0;
}

int cfx_extents_can_pass(void* sim, int agentId, int x, int y) {
  if (!sim) return 0;
  int w, h;
  cfx_sim_wh(sim, &w, &h);
  if (x < 0 || y < 0 || x >= w || y >= h) return 0;
  return cfx_extents_can_pass_cell(sim, agentId, y * w + x);
}

void cfx_extents_cleanup(void* sim) {
  if (!sim) return;
  cfx::extentsContext(sim) = {};
}

} // extern "C"
