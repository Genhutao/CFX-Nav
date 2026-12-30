#pragma once
#include "cfx_extents.h"
#include <vector>

namespace cfx {
// One object per Sim. The extension never depends on the Sim byte layout.
struct ExtentsContext {
  bool enabled = false;
  std::vector<cfx_extent_t> extents;
};
ExtentsContext& extentsContext(void* sim);
}
