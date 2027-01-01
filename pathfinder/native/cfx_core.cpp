/* ============================================================================
 * CFX-Nav 原生计算核心（C++17，零依赖，C ABI 导出）
 * 联合文件：cfx_main.go（cgo 绑定 + 基准 + SSE 服务）
 *
 * 相对 JS 版的优化（重写时主动实施）：
 *   ⑤ 分组 Dial 场求解：边权 {1,√2} 缩放为整数 {1000,1414}，循环桶单趟精确
 *      O(V+E)，替代最多 24 轮全图 Gauss-Seidel 扫掠；
 *   ① 走廊序保持闭式推进：廊内成员按弧长排序后队首→队尾单趟扫，
 *      p'=min(p+v·dt, p_prev-gap)，无配对测距、无振荡可能（降维兑现到物理层）；
 *   ② 休眠收益被①结构性吸收：廊内成员天然豁免双 EMA/受困记账/分离力；
 *   ④ 计数排序数据布局：每帧一趟按格排序个体，occ/拥挤度/分离索引同趟导出。
 *   ⑥ 丝滑运动（2026-09-11）：全局加速度限幅 + 廊内跟驰模型（间距比例跟随，
 *      扰动向后衰减）+ 横向缓收敛 0.12 + 分离冲量化（消隔帧脉冲）+ 移除瞬移让位。
 *
 * 游戏兼容面：多场（每终点一个位势场，≤8）、逐个体换场、动态涂墙（增量脏标）、
 * 任意矩形地图、纯 C ABI（dlopen / cgo / WASM-emscripten 均可接入）。
 * ========================================================================== */
#include <cstdint>
#include <cstring>
#include <cstdio>
#include <cmath>
#include <vector>
#include <string>
#include <array>
#include <algorithm>
#if defined(__AVX2__) && defined(__BMI2__) && (defined(__GNUC__) || defined(__clang__))
#define CFX_BATCHED_SEPARATION
#include <immintrin.h>
#else
#include <xmmintrin.h>
#endif
#include <omp.h>
#include "cfx_extents_internal.hpp"

namespace cfx {

static inline float fast_inv_sqrt(float x) {
  __m128 r = _mm_rsqrt_ss(_mm_set_ss(x));
  float y = _mm_cvtss_f32(r);
  return y * (1.5f - 0.5f * x * y * y); // 1阶 Newton-Raphson，单精度全精度
}

static const int   MAX_FIELDS = 8;
static const int   SCALE      = 1000;              /* 代价整数缩放 */
static const int   W_STRAIGHT = 1000, W_DIAG = 1414;
static const int   IINF       = 1 << 29;
static const int   NB[8][2]   = {{1,0},{-1,0},{0,1},{0,-1},{1,1},{1,-1},{-1,1},{-1,-1}};
static const int   NBW[8]     = {W_STRAIGHT,W_STRAIGHT,W_STRAIGHT,W_STRAIGHT,
                                 W_DIAG,W_DIAG,W_DIAG,W_DIAG};

/* ---------------- 确定性 PRNG（mulberry32） ---------------- */
struct Rng {
  uint32_t s;
  void seed(uint32_t v){ s = v; }
  float next(){ s += 0x6D2B79F5u; uint32_t t = s;
    t = (t ^ (t >> 15)) * (t | 1u); t ^= t + ((t ^ (t >> 7)) * (t | 61u));
    return (float)((t ^ (t >> 14)) >> 8) / 16777216.0f; }
  int irange(int lo, int hi){ return lo + (int)(next() * (float)(hi - lo + 1)) % (hi - lo + 1); }
};

struct RiderRef {
  int32_t idx;
  float   prog;
};

struct Corridor {
  int axis, dir;            /* axis 0=水平 1=垂直 2=主对角线(X+Y) 3=反对角线(X-Y)；dir=±1 沿轴推进方向 */
  int x0, x1, y0, y1;       /* bbox */
  int len, w;               /* 主轴长度 / 横截宽度 */
  bool dead;
  float jamScore = 0.f;     /* 实时拥挤度评分 [0, 1]，>0.4 触发入口回溢绕路拒入 */
  float sx = 0.f, sy = 0.f; /* 走廊起点世界浮点坐标 */
  float dx = 0.f, dy = 0.f; /* 走廊主轴单位推进方向向量 */
  float nx = 0.f, ny = 0.f; /* 走廊横向单位法向量 */
  std::vector<RiderRef> members;   /* 本帧成员（带预计算 prog），帧首重建 */
};

struct Field {
  int gx = -1, gy = -1;                       /* 目标格 */
  std::vector<float>   cost;                  /* 浮点代价（格） */
  std::vector<int32_t> dist;                  /* 整数缩放代价（Dial 工作区） */
  std::vector<float>   dirX, dirY;            /* 连续方向场，剔除冗余临时数组大幅节省 60MB+ 内存 */
  std::vector<int32_t> cellCorr;              /* 格 → 走廊下标，-1=自由区 */
  std::vector<Corridor> corrs;
  std::vector<int32_t> activeCorrs;           /* 活跃走廊索引集合（消除空走廊全量扫描） */
  float readiness = 0;

  // Only active goals need full-size arrays. New slots have no route yet.
  void prepare(int n) {
    if (int(cost.size())==n) return;
    cost.assign(n,1e9f); dist.assign(n,IINF);
    dirX.assign(n,0.f); dirY.assign(n,0.f);
    cellCorr.assign(n,-1);
    readiness=0.f;
  }
};

struct Agent {
  float x, y, prx, pry, vx, vy;
  float speed;
  float v = 0;                                /* 当前标量速度（格/tick@16.7ms），加速度限幅平滑 */
  float ix = 0, iy = 0;                       /* 分离冲量缓冲（跨帧衰减释放，消隔帧脉冲） */
  float emaX, emaY, slowX, slowY;             /* 双时间尺度 */
  int   stuckT, slowT;
  int   corr;                                 /* 走廊承诺，-1=自由 */
  int   releaseT = -9999;                     /* 最近一次被队列释放的 tick（冷却期内禁止重吸收） */
  int   lane = -1;                            /* [废弃] 离散车道方案残留（已改连续横向流线），仅初始化/重置写入、零读取；删除需同步改 computeCorridors 与 audit_runner/test_corridor_opt.cpp */
  int   laneCd = 0;                           /* [废弃] 同上，保留以防车道方案复活 */
  int   advTick = -1;                         /* 最近一次推进的 tick，杜绝单帧重复步进跳跃 */
  int   field;
  bool  dead;
  int   spawnTick;
  float travel, optimal;                      /* 伸展率统计 */
  int8_t detourSign = 0;                      /* 偏航绕路意图滞回：+1=左绕, -1=右绕, 0=顺流 */
  int8_t detourTimer = 0;                     /* 绕路持续/阻尼衰减计时器 */
};

// One 24-byte entry per live actor. Low bits of group encode the field,
// other bits encode corridor + 1 (zero for actors outside corridors).
struct alignas(8) HotAgent {
  float x, y, dirX, dirY;
  uint32_t group;
  int32_t agentIdx;
};
static_assert(sizeof(HotAgent)==24, "unexpected hot actor layout");

struct CellBin {
  int32_t start;
  int32_t count;
  int32_t cur; // scatter cursor, then the 9-bit occupied-neighbour mask
};

struct Sim {
  int w = 0, h = 0, V = 0;
  std::vector<uint8_t> blocked;
  std::vector<uint8_t> clearance;             /* 拓扑通道净空宽度 [1..4]，用于流阻加权 */
  std::vector<uint8_t> wallMask;              /* 预烘焙 8-bit 墙体掩码：Bit0..3 正交墙，Bit4..7 外凸角 */
  int openCount = 0;
  Field fields[MAX_FIELDS];
  int nFields = 0;

  // Owned by this simulation, including when separate games run in parallel.
  ExtentsContext extents;
  std::array<std::vector<int32_t>,3> dialBuckets;
  bool maskReady = false;
  std::vector<float> rawDirX, rawDirY;
  struct alignas(64) RiderScratch {
    std::vector<int> counts, offsets;
    std::vector<RiderRef> sorted;
  };
  std::vector<RiderScratch> riderScratch;
  struct ExitBatch { int first, count; float newJam; };
  std::vector<std::vector<int>> corridorOffsets;
  std::vector<ExitBatch> exitBatches;
  std::vector<RiderRef> exitRequests;
#ifdef CFX_AUDIT_TEAMS
  int observedCorridorTeam = 0;
#endif

  std::vector<Agent> agents;
  std::vector<HotAgent> hotAgents;            /* 空间物理连续的紧凑热数据缓冲池 */
  /* 紧凑空间网格与计数排序工作区（CellBin 组合体保证单 Cacheline 命中，零全量清零） */
  std::vector<CellBin> grid;
  std::vector<int32_t> order;
  std::vector<int32_t> activeCells;           /* 稀疏活跃网格索引列表（O(N) 极速重构） */
  std::vector<int32_t> agentCell;             /* 紧凑临时缓存：每帧 agent 所在 cellId，消灭重复计算与非连续访存 */
  // Compact occupancy for large maps; used only by separation. One bit
  // per cell keeps the 3-row neighbourhood stencil in cache.
  std::vector<uint32_t> occupiedWords;
  bool gridValid = false;                     /* 空间网格有效性标记，避免每帧双重重复排序 */

  inline float getOcc(int cell) const {
    return 0.5f * (float)grid[cell].count;
  }

  Rng rng;
  int tick = 0;
  int flagCorr = 1, flagClosedQ = 1;
  int flagResolveWall = 1;
  bool corrDirty = true;
  bool mapDirty = false;
  int lastCorrRebuild = 0;

  /* 统计 */
  int arrived = 0, lost = 0;
  int64_t midEntry = 0;                     /* 自由→入廊且 prog>1 的中途吸收计数（路径复用兑现量） */
  int64_t opsField = 0, opsSep = 0, opsCorr = 0;
  float travelSum = 0, optimalSum = 0;
  int makespan = 0;
  std::string eventLog;

  inline int id(int x,int y) const { return y*w + x; }
  inline bool inb(int x,int y) const { return x>=0 && y>=0 && x<w && y<h; }
  inline int clampC(float x) const { int xi=(int)x; return xi<0?0:(xi>=w?w-1:xi); }
  inline int clampR(float y) const { int yi=(int)y; return yi<0?0:(yi>=h?h-1:yi); }
};

ExtentsContext& extentsContext(void* sim) {
  return static_cast<Sim*>(sim)->extents;
}

// A serialized OpenMP parallel region still enters the runtime on small maps.
template<class Body> static inline void forRows(const Sim& s,const Body& body) {
  if (s.V<65536 || omp_get_max_threads()<2) {
    for (int y=0;y<s.h;++y) body(y);
  } else {
    #pragma omp parallel for schedule(static)
    for (int y=0;y<s.h;++y) body(y);
  }
}

/* Separable, capped Chebyshev distance. Horizontal distances fit in a byte.
 * A wall in row y+d contributes max(abs(d), horizontal distance), so the
 * 7-row vertical minimum is exact at the required cap of four. The mask
 * buffer is scratch here and is rebuilt by recountOpen immediately after. */
static void computeClearance(Sim& S) {
  const int w=S.w, h=S.h;
  S.clearance.resize(S.V);
  S.wallMask.resize(S.V);
  forRows(S,[&](int y) {
    const uint8_t* __restrict b=S.blocked.data();
    uint8_t* __restrict first=S.wallMask.data();
    const int row=y*w;
    auto border=[&](int x) {
      int r=4;
      for (int k=std::max(0,x-3);k<=std::min(w-1,x+3);++k)
        if (b[row+k]) r=std::min(r,std::abs(k-x));
      first[row+x]=uint8_t(r);
    };
    for (int x=0;x<std::min(3,w);++x) border(x);
    #pragma omp simd
    for (int x=3;x<w-3;++x) {
      const int i=row+x;
      uint8_t v=b[i], n=!v;
      v|=b[i-1] | b[i+1]; n+=!v;
      v|=b[i-2] | b[i+2]; n+=!v;
      v|=b[i-3] | b[i+3]; n+=!v;
      first[i]=n;
    }
    for (int x=std::max(3,w-3);x<w;++x) border(x);
  });
  forRows(S,[&](int y) {
    const uint8_t* __restrict first=S.wallMask.data();
    uint8_t* __restrict out=S.clearance.data()+w*y;
    const uint8_t *base=first+w*y;
    const uint8_t *a=first+w*std::max(0,y-1), *b1=first+w*std::min(h-1,y+1);
    const uint8_t *c=first+w*std::max(0,y-2), *d=first+w*std::min(h-1,y+2);
    const uint8_t *e=first+w*std::max(0,y-3), *f=first+w*std::min(h-1,y+3);
    #pragma omp simd
    for (int x=0;x<w;++x) {
      const uint8_t p=std::min(a[x],b1[x]), q=std::min(c[x],d[x]), r=std::min(e[x],f[x]);
      const uint8_t v=std::min<uint8_t>(base[x],p<1 ? 1 : p);
      const uint8_t t=std::min<uint8_t>(v,q<2 ? 2 : q);
      out[x]=std::min<uint8_t>(t,r<3 ? 3 : r);
    }
  });
}

// A diagonal is an exposed corner only if both adjoining sides are clear.
static inline uint8_t sideMask(const Sim& S,int i) {
  const int w=S.w, x=i%w;
  const auto& b=S.blocked;
  const bool l=!x || b[i-1],r=x+1==w || b[i+1];
  const bool u=i<w || b[i-w],d=i>=S.V-w || b[i+w];
  return uint8_t(l | (r<<1) | (u<<2) | (d<<3) |
    ((!l && !u && b[i-w-1])<<4) | ((!r && !u && b[i-w+1])<<5) |
    ((!l && !d && b[i+w-1])<<6) | ((!r && !d && b[i+w+1])<<7));
}

static void computeWallMask(Sim& S) {
  const int w=S.w,h=S.h;
  S.wallMask.resize(S.V);
  forRows(S,[&](int y) {
    const uint8_t* __restrict b=S.blocked.data();
    uint8_t* __restrict mask=S.wallMask.data();
    const int row=y*w;
    auto border=[&](int i) { mask[i]=b[i] ? 255 : sideMask(S,i); };
    if (!y || y==h-1 || w<3) {
      for (int x=0;x<w;++x) border(row+x);
      return;
    }
    border(row); border(row+w-1);
    #pragma omp simd
    for (int x=1;x<w-1;++x) {
      const int i=row+x;
      const uint8_t l=b[i-1],r=b[i+1],u=b[i-w],d=b[i+w];
      const uint8_t sides=l|(r<<1)|(u<<2)|(d<<3);
      const uint8_t corners= ((b[i-w-1]&~(l|u))<<4) | ((b[i-w+1]&~(r|u))<<5)
                           | ((b[i+w-1]&~(l|d))<<6) | ((b[i+w+1]&~(r|d))<<7);
      mask[i]=uint8_t(-b[i] | sides | corners);
    }
  });
  S.maskReady=true;
}

// All edges cost at least 910. No two vertices in the same 910-unit
// interval can improve one another, so the interval can be settled in any
// order. Even a 1,414-unit diagonal reaches at most two intervals ahead.
// An improvement within the same pending interval needs no extra entry.
static int dialSolve(Sim& S, Field& F, int g) {
  constexpr int span=W_STRAIGHT-90;
  static_assert(W_DIAG+30<=2*span,"an edge could skip both pending intervals");
  if (!S.maskReady) computeWallMask(S);
  auto& buckets=S.dialBuckets;
  int* __restrict d=F.dist.data();
  const uint8_t* __restrict walls=S.wallMask.data();
  const uint8_t* __restrict clear=S.clearance.data();
  std::fill_n(d,S.V,IINF);
  d[g]=0;
  buckets[0].push_back(g);
  const int w=S.w;
  int visited=0;
  for (int page=0,base=0;;++page,base+=span) {
    auto& current=buckets[page%3];
    auto& upcoming=buckets[(page+1)%3];
    auto& later=buckets[(page+2)%3];
    if (current.empty() && upcoming.empty()) break;
    const int boundary=base+2*span;
    for (int u:current) {
      const int du=d[u];
      if (du<base) continue; // stale after a decrease across an interval
      ++visited;
      auto relax=[&](int v,int edge) {
        const int old=d[v];
        const int alt=du+edge+30-30*clear[v];
        if (alt>=old) return;
        d[v]=alt;
        if (alt<boundary) {
          if (old>=boundary || old==IINF) upcoming.push_back(v);
        } else if (old==IINF) {
          later.push_back(v);
        }
      };
      const uint8_t mask=walls[u]==255 ? sideMask(S,u) : walls[u];
      if (!(mask&1)) relax(u-1,W_STRAIGHT);
      if (!(mask&2)) relax(u+1,W_STRAIGHT);
      if (!(mask&4)) relax(u-w,W_STRAIGHT);
      if (!(mask&8)) relax(u+w,W_STRAIGHT);
      if (!(mask&0x15)) relax(u-w-1,W_DIAG);
      if (!(mask&0x26)) relax(u-w+1,W_DIAG);
      if (!(mask&0x49)) relax(u+w-1,W_DIAG);
      if (!(mask&0x8a)) relax(u+w+1,W_DIAG);
    }
    current.clear();
  }
  S.opsField+=visited;
  return visited-int(S.blocked[g]!=0);
}

/* 每个仿真实例只保留一对流场工作数组，多个目标按顺序复用。 */
static void computeField(Sim& S, Field& F){
  const int V = S.V, w = S.w, h = S.h;
  if (F.gx < 0) return;
  F.prepare(V);
  const int r=dialSolve(S, F, F.gy * w + F.gx);

  S.rawDirX.resize(V);
  S.rawDirY.resize(V);

  const int* __restrict dist     = F.dist.data();
  const uint8_t* __restrict blk  = S.blocked.data();
  const uint8_t* __restrict clr  = S.clearance.empty() ? nullptr : S.clearance.data();
  float* __restrict cost         = F.cost.data();
  float* __restrict rawX         = S.rawDirX.data();
  float* __restrict rawY         = S.rawDirY.data();
  float* __restrict dirX         = F.dirX.data();
  float* __restrict dirY         = F.dirY.data();

  /* ==================== PASS 1: 代价重建 + 父指针 + 中心差分单趟融合 ==================== */
  const uint8_t* __restrict walls = S.wallMask.data();
  forRows(S,[&](int y) {
    for (int x=0;x<w;++x) {
      const int i=y*w+x;
      if (blk[i] || dist[i] >= IINF) {
        cost[i] = 1e9f;
        rawX[i] = 0.f;
        rawY[i] = 0.f;
        continue;
      }

      cost[i] = (float)dist[i] / (float)SCALE;
      const uint8_t mask=walls[i];
      const int cL=(mask&1) ? dist[i] : dist[i-1];
      const int cR=(mask&2) ? dist[i] : dist[i+1];
      const int cU=(mask&4) ? dist[i] : dist[i-w];
      const int cD=(mask&8) ? dist[i] : dist[i+w];

      const float gx = (float)(cL - cR);
      const float gy = (float)(cU - cD);
      const float glen2 = gx * gx + gy * gy;

      if (glen2 > 1e-4f) {
        const float invG = fast_inv_sqrt(glen2);
        rawX[i] = gx * invG;
        rawY[i] = gy * invG;
      } else {
        // 平坦极小值区：即席查找最优父指针兜底，零全局数组存储
        int best = -1, bc = dist[i] + 1;
        int minNeighDist = dist[i], minNeigh = -1;
        for (int k = 0; k < 8; k++) {
          const int nx = x + NB[k][0], ny = y + NB[k][1];
          if (nx < 0 || nx >= w || ny < 0 || ny >= h) continue;
          const int v = ny * w + nx;
          if (blk[v] || dist[v] >= IINF) continue;
          if (NB[k][0] && NB[k][1]) {
            if (blk[y * w + nx] || blk[ny * w + x]) continue;
          }
          const int clVal = clr ? (int)clr[v] : 1;
          const int discount = (clVal - 1) * 30;
          const int cc = dist[v] + (NBW[k] - discount);
          if (cc < bc) { bc = cc; best = v; }
          if (dist[v] < minNeighDist) { minNeighDist = dist[v]; minNeigh = v; }
        }
        if (best < 0 && minNeigh >= 0) best = minNeigh;

        if (best >= 0) {
          float dx = (float)(best % w - x), dy = (float)(best / w - y);
          float pl = std::sqrt(dx * dx + dy * dy);
          if (pl < 1e-9f) pl = 1.0f;
          rawX[i] = dx / pl;
          rawY[i] = dy / pl;
        } else {
          rawX[i] = 0.f;
          rawY[i] = 0.f;
        }
      }
    }
  });

  // Four-neighbour diffusion in a fixed order. Blocked and unreachable
  // neighbours were explicitly zeroed by the previous pass.
  forRows(S,[&](int y) {
    const int row=y*w;
    for (int x=0;x<w;++x) {
      const int i = row + x;
      if (blk[i] || dist[i] >= IINF) {
        dirX[i] = 0.f; dirY[i] = 0.f;
        continue;
      }

      float ax = rawX[i] * 2.0f, ay = rawY[i] * 2.0f;
      const uint8_t mask=walls[i];
      if (!(mask&1)) { ax+=rawX[i-1]; ay+=rawY[i-1]; }
      if (!(mask&2)) { ax+=rawX[i+1]; ay+=rawY[i+1]; }
      if (!(mask&4)) { ax+=rawX[i-w]; ay+=rawY[i-w]; }
      if (!(mask&8)) { ax+=rawX[i+w]; ay+=rawY[i+w]; }

      const float sl2 = ax * ax + ay * ay;
      if (sl2 > 1e-10f) {
        const float invSl = fast_inv_sqrt(sl2);
        dirX[i] = ax * invSl;
        dirY[i] = ay * invSl;
      } else {
        dirX[i] = rawX[i];
        dirY[i] = rawY[i];
      }
    }
  });

  F.readiness = S.openCount ? (float)r / (float)S.openCount : 0.0f;
}

static void setupCorridorGeometry(Corridor& c) {
  static const float INV_SQRT2 = 0.70710678f;
  if (c.axis == 0) {
    c.dx = c.dir > 0 ? 1.0f : -1.0f; c.dy = 0.0f;
    c.nx = 0.0f; c.ny = 1.0f;
    c.sx = c.dir > 0 ? (float)c.x0 : (float)c.x1 + 1.0f;
    c.sy = 0.0f;
    c.len = c.x1 - c.x0 + 1;
    c.w   = c.y1 - c.y0 + 1;
  } else if (c.axis == 1) {
    c.dx = 0.0f; c.dy = c.dir > 0 ? 1.0f : -1.0f;
    c.nx = 1.0f; c.ny = 0.0f;
    c.sx = 0.0f;
    c.sy = c.dir > 0 ? (float)c.y0 : (float)c.y1 + 1.0f;
    c.len = c.y1 - c.y0 + 1;
    c.w   = c.x1 - c.x0 + 1;
  } else if (c.axis == 2) { // 主对角线 (X+Y)
    c.dx = c.dir > 0 ? INV_SQRT2 : -INV_SQRT2;
    c.dy = c.dir > 0 ? INV_SQRT2 : -INV_SQRT2;
    c.nx = -INV_SQRT2; c.ny = INV_SQRT2;
    c.sx = c.dir > 0 ? (float)c.x0 : (float)c.x1 + 1.0f;
    c.sy = c.dir > 0 ? (float)c.y0 : (float)c.y1 + 1.0f;
    c.len = (int)(std::max(c.x1 - c.x0, c.y1 - c.y0) * 1.41421356f) + 1;
    c.w   = 1;
  } else { // 反对角线 (X-Y)
    c.dx = c.dir > 0 ? INV_SQRT2 : -INV_SQRT2;
    c.dy = c.dir > 0 ? -INV_SQRT2 : INV_SQRT2;
    c.nx = INV_SQRT2; c.ny = INV_SQRT2;
    c.sx = c.dir > 0 ? (float)c.x0 : (float)c.x1 + 1.0f;
    c.sy = c.dir > 0 ? (float)c.y1 + 1.0f : (float)c.y0;
    c.len = (int)(std::max(c.x1 - c.x0, c.y1 - c.y0) * 1.41421356f) + 1;
    c.w   = 1;
  }
}

/* ==================== 巨型走廊：游程提取(含斜向) → 贪心认领 → 同向合并 ==================== */
static void computeCorridors(Sim& S, Field& F){
  const int w = S.w, h = S.h, V = S.V;
  F.corrs.clear();
  F.activeCorrs.clear();
  std::fill(F.cellCorr.begin(), F.cellCorr.end(), -1);
  const int minRunLen = w > 1000 ? 8 : 4;
  struct Run { int axis, dir, x0, x1, y0, y1; };
  std::vector<Run> runs;
  for (int y = 1; y < h - 1; y++) {           /* 水平 run：|dx|>1.2|dy| 且 |dx|>0.3 */
    int x = 1;
    while (x < w - 1) {
      const int i0 = y * w + x; int d = 0;
      if (!S.blocked[i0] && F.dist[i0] < IINF) {
        const float dx = F.dirX[i0];
        if (std::fabs(dx) > std::fabs(F.dirY[i0]) * 1.2f && std::fabs(dx) > 0.3f) d = dx > 0 ? 1 : -1;
      }
      if (!d) { x++; continue; }
      int x1 = x;
      while (x1 + 1 < w - 1) {
        const int v = y * w + x1 + 1;
        if (S.blocked[v] || F.dist[v] >= IINF) break;
        if (!(std::fabs(F.dirX[v]) > std::fabs(F.dirY[v]) * 1.2f && (F.dirX[v] > 0 ? 1 : -1) == d)) break;
        x1++;
      }
      if (x1 - x + 1 >= minRunLen) runs.push_back({0, d, x, x1, y, y});
      x = x1 + 1;
    }
  }
  for (int x = 1; x < w - 1; x++) {           /* 垂直 run */
    int y = 1;
    while (y < h - 1) {
      const int i0 = y * w + x; int d = 0;
      if (!S.blocked[i0] && F.dist[i0] < IINF) {
        const float dy = F.dirY[i0];
        if (std::fabs(dy) > std::fabs(F.dirX[i0]) * 1.2f && std::fabs(dy) > 0.3f) d = dy > 0 ? 1 : -1;
      }
      if (!d) { y++; continue; }
      int y1 = y;
      while (y1 + 1 < h - 1) {
        const int v = (y1 + 1) * w + x;
        if (S.blocked[v] || F.dist[v] >= IINF) break;
        if (!(std::fabs(F.dirY[v]) > std::fabs(F.dirX[v]) * 1.2f && (F.dirY[v] > 0 ? 1 : -1) == d)) break;
        y1++;
      }
      if (y1 - y + 1 >= minRunLen) runs.push_back({1, d, x, x, y, y1});
      y = y1 + 1;
    }
  }

  /* 主对角线 run (axis=2)：斜向 45° ↘ 或 ↖ */
  for (int sy = 1; sy < h - 4; sy++) {
    int x = 1, y = sy;
    while (x < w - 1 && y < h - 1) {
      const int i0 = y * w + x; int d = 0;
      if (!S.blocked[i0] && F.dist[i0] < IINF) {
        const float dx = F.dirX[i0], dy = F.dirY[i0];
        if (dx * dy > 0.04f && std::fabs(dx) > 0.25f && std::fabs(dy) > 0.25f) d = dx > 0 ? 1 : -1;
      }
      if (!d) { x++; y++; continue; }
      int len = 1;
      while (x + len < w - 1 && y + len < h - 1) {
        const int v = (y + len) * w + (x + len);
        if (S.blocked[v] || F.dist[v] >= IINF) break;
        const float dx = F.dirX[v], dy = F.dirY[v];
        if (!(dx * dy > 0.04f && (dx > 0 ? 1 : -1) == d)) break;
        len++;
      }
      if (len >= minRunLen) runs.push_back({2, d, x, x + len - 1, y, y + len - 1});
      x += len; y += len;
    }
  }
  for (int sx = 2; sx < w - 4; sx++) {
    int x = sx, y = 1;
    while (x < w - 1 && y < h - 1) {
      const int i0 = y * w + x; int d = 0;
      if (!S.blocked[i0] && F.dist[i0] < IINF) {
        const float dx = F.dirX[i0], dy = F.dirY[i0];
        if (dx * dy > 0.04f && std::fabs(dx) > 0.25f && std::fabs(dy) > 0.25f) d = dx > 0 ? 1 : -1;
      }
      if (!d) { x++; y++; continue; }
      int len = 1;
      while (x + len < w - 1 && y + len < h - 1) {
        const int v = (y + len) * w + (x + len);
        if (S.blocked[v] || F.dist[v] >= IINF) break;
        const float dx = F.dirX[v], dy = F.dirY[v];
        if (!(dx * dy > 0.04f && (dx > 0 ? 1 : -1) == d)) break;
        len++;
      }
      if (len >= minRunLen) runs.push_back({2, d, x, x + len - 1, y, y + len - 1});
      x += len; y += len;
    }
  }

  /* 反对角线 run (axis=3)：斜向 135° ↗ 或 ↙ */
  for (int sy = 4; sy < h - 1; sy++) {
    int x = 1, y = sy;
    while (x < w - 1 && y > 1) {
      const int i0 = y * w + x; int d = 0;
      if (!S.blocked[i0] && F.dist[i0] < IINF) {
        const float dx = F.dirX[i0], dy = F.dirY[i0];
        if (dx * dy < -0.04f && std::fabs(dx) > 0.25f && std::fabs(dy) > 0.25f) d = dx > 0 ? 1 : -1;
      }
      if (!d) { x++; y--; continue; }
      int len = 1;
      while (x + len < w - 1 && y - len > 1) {
        const int v = (y - len) * w + (x + len);
        if (S.blocked[v] || F.dist[v] >= IINF) break;
        const float dx = F.dirX[v], dy = F.dirY[v];
        if (!(dx * dy < -0.04f && (dx > 0 ? 1 : -1) == d)) break;
        len++;
      }
      if (len >= minRunLen) runs.push_back({3, d, x, x + len - 1, y - len + 1, y});
      x += len; y -= len;
    }
  }
  for (int sx = 2; sx < w - 4; sx++) {
    int x = sx, y = h - 2;
    while (x < w - 1 && y > 1) {
      const int i0 = y * w + x; int d = 0;
      if (!S.blocked[i0] && F.dist[i0] < IINF) {
        const float dx = F.dirX[i0], dy = F.dirY[i0];
        if (dx * dy < -0.04f && std::fabs(dx) > 0.25f && std::fabs(dy) > 0.25f) d = dx > 0 ? 1 : -1;
      }
      if (!d) { x++; y--; continue; }
      int len = 1;
      while (x + len < w - 1 && y - len > 1) {
        const int v = (y - len) * w + (x + len);
        if (S.blocked[v] || F.dist[v] >= IINF) break;
        const float dx = F.dirX[v], dy = F.dirY[v];
        if (!(dx * dy < -0.04f && (dx > 0 ? 1 : -1) == d)) break;
        len++;
      }
      if (len >= minRunLen) runs.push_back({3, d, x, x + len - 1, y - len + 1, y});
      x += len; y -= len;
    }
  }
  S.opsCorr += V * 2;
  /* 贪心认领：长 run 优先；自由格 <40% 放弃 */
  std::sort(runs.begin(), runs.end(), [](const Run& a, const Run& b){
    return (b.x1 - b.x0 + b.y1 - b.y0) < (a.x1 - a.x0 + a.y1 - a.y0); });
  for (auto& r : runs) {
    const int rl = r.axis < 2 ? (r.x1 - r.x0 + r.y1 - r.y0 + 1) : (r.x1 - r.x0 + 1);
    int free0 = 0;
    if (r.axis < 2) {
      for (int yy = r.y0; yy <= r.y1; yy++) for (int xx = r.x0; xx <= r.x1; xx++)
        if (F.cellCorr[yy * w + xx] < 0) free0++;
    } else if (r.axis == 2) {
      for (int k = 0; k <= r.x1 - r.x0; k++)
        if (F.cellCorr[(r.y0 + k) * w + (r.x0 + k)] < 0) free0++;
    } else {
      for (int k = 0; k <= r.x1 - r.x0; k++)
        if (F.cellCorr[(r.y1 - k) * w + (r.x0 + k)] < 0) free0++;
    }
    if (free0 * 100 < rl * 20) continue;
    Corridor c; c.axis = r.axis; c.dir = r.dir;
    c.x0 = r.x0; c.x1 = r.x1; c.y0 = r.y0; c.y1 = r.y1; c.dead = false;
    const int ci = (int)F.corrs.size();
    if (r.axis < 2) {
      for (int yy = r.y0; yy <= r.y1; yy++) for (int xx = r.x0; xx <= r.x1; xx++) {
        const int v = yy * w + xx;
        if (!S.blocked[v] && F.cellCorr[v] < 0) F.cellCorr[v] = ci;
      }
    } else if (r.axis == 2) {
      for (int k = 0; k <= r.x1 - r.x0; k++) {
        const int v = (r.y0 + k) * w + (r.x0 + k);
        if (!S.blocked[v] && F.cellCorr[v] < 0) F.cellCorr[v] = ci;
      }
    } else {
      for (int k = 0; k <= r.x1 - r.x0; k++) {
        const int v = (r.y1 - k) * w + (r.x0 + k);
        if (!S.blocked[v] && F.cellCorr[v] < 0) F.cellCorr[v] = ci;
      }
    }
    setupCorridorGeometry(c);
    F.corrs.push_back(std::move(c));
  }
  /* 同向合并：同轴同向、横向间隔≤1、轴向重叠或串联 (基于并查集 O(1) 拓扑合并) */
  const int initCorrs = (int)F.corrs.size();
  std::vector<int> corrParent(initCorrs);
  for (int k = 0; k < initCorrs; k++) corrParent[k] = k;
  auto findCorr = [&](int u) {
    int root = u;
    while (root != corrParent[root]) root = corrParent[root];
    int curr = u;
    while (curr != root) { int nxt = corrParent[curr]; corrParent[curr] = root; curr = nxt; }
    return root;
  };

  bool merged = true; int pass = 0;
  while (merged && pass++ < 8) {
    merged = false;
    for (size_t i = 0; i < F.corrs.size(); i++) {
      auto& a = F.corrs[i]; if (a.dead || a.axis >= 2) continue;
      for (size_t j = i + 1; j < F.corrs.size(); j++) {
        auto& b = F.corrs[j];
        if (b.dead || a.axis != b.axis || a.dir != b.dir) continue;

        bool canMerge = false;
        if (a.axis == 0) { // 水平走廊
          // 1. 并排多车道拓扑合并 (横向相邻 y 间隔 <= 1，轴向重叠率 >= 40%)
          if (b.y0 <= a.y1 + 1 && a.y0 <= b.y1 + 1) {
            const int ov = std::min(a.x1, b.x1) - std::max(a.x0, b.x0);
            const int minLen = std::min(a.x1 - a.x0, b.x1 - b.x0) + 1;
            if (ov >= (int)(minLen * 0.40f)) canMerge = true;
          }
          // 2. 串联同截面贯通合并 (纵向高度完全一致，首尾无缝对接或微间隙 <= 2)
          if (!canMerge && a.y0 == b.y0 && a.y1 == b.y1) {
            if (a.x1 + 2 >= b.x0 && b.x1 + 2 >= a.x0) canMerge = true;
          }
        } else { // 垂直走廊
          // 1. 并排多车道拓扑合并 (横向相邻 x 间隔 <= 1，轴向重叠率 >= 40%)
          if (b.x0 <= a.x1 + 1 && a.x0 <= b.x1 + 1) {
            const int ov = std::min(a.y1, b.y1) - std::max(a.y0, b.y0);
            const int minLen = std::min(a.y1 - a.y0, b.y1 - b.y0) + 1;
            if (ov >= (int)(minLen * 0.40f)) canMerge = true;
          }
          // 2. 串联同截面贯通合并 (横向宽度完全一致，首尾无缝对接或微间隙 <= 2)
          if (!canMerge && a.x0 == b.x0 && a.x1 == b.x1) {
            if (a.y1 + 2 >= b.y0 && b.y1 + 2 >= a.y0) canMerge = true;
          }
        }

        if (canMerge) {
          a.x0 = std::min(a.x0, b.x0); a.x1 = std::max(a.x1, b.x1);
          a.y0 = std::min(a.y0, b.y0); a.y1 = std::max(a.y1, b.y1);
          corrParent[findCorr((int)j)] = findCorr((int)i);
          b.dead = true; merged = true;
        }
      }
    }
  }

  std::vector<int32_t> reindex(F.corrs.size(), -1);
  int nn = 0;
  for (size_t i = 0; i < F.corrs.size(); i++) if (!F.corrs[i].dead) reindex[i] = nn++;
  std::vector<Corridor> nal;
  nal.reserve(nn);
  for (size_t i = 0; i < F.corrs.size(); i++) if (reindex[i] >= 0) nal.push_back(std::move(F.corrs[i]));

  std::vector<int32_t> finalMap(initCorrs, -1);
  for (int i = 0; i < initCorrs; i++) {
    int root = findCorr(i);
    finalMap[i] = reindex[root];
  }

  /* 单趟 OpenMP 全核并行完成走廊格位映射 */
  #pragma omp parallel for schedule(static, 1024) if(S.V >= 65536)
  for (int v = 0; v < S.V; v++) {
    const int ci = F.cellCorr[v];
    F.cellCorr[v] = (ci >= 0 && ci < initCorrs) ? finalMap[ci] : -1;
  }
  for (auto& c : nal) {
    setupCorridorGeometry(c);
    c.members.clear();
  }
  F.corrs = std::move(nal);
  const int fi = (int)(&F - S.fields);
  for (auto& a : S.agents) {
    if (a.dead || a.field != fi || a.corr < 0) continue;
    const int cell = S.id(S.clampC(a.x), S.clampR(a.y));
    const int nc = F.cellCorr[cell];
    if (nc >= 0 && F.cost[cell] >= 5.0f) { a.corr = nc; continue; }   /* 平滑迁移，流线连续 */
    a.corr = -1; a.lane = -1; a.laneCd = 0; a.releaseT = S.tick;
  }
}

static void rebuildCorridors(Sim& S) {
  for (int i=0; i<S.nFields; ++i) computeCorridors(S, S.fields[i]);
  S.corrDirty = false;
  S.lastCorrRebuild = S.tick;
}

static void clearRiders(Sim& S) {
  for (int i=0; i<S.nFields; ++i) {
    auto& f = S.fields[i];
    f.activeCorrs.clear();
    for (auto& c : f.corrs) {
      c.members.clear();
      c.jamScore = 0;
    }
  }
}

/* ==================== 场景生成（移植自 bench-metrics.js，种子确定） ==================== */
static void borderWalls(Sim& S){
  for (int x = 0; x < S.w; x++) { S.blocked[S.id(x,0)] = 1; S.blocked[S.id(x,S.h-1)] = 1; }
  for (int y = 0; y < S.h; y++) { S.blocked[S.id(0,y)] = 1; S.blocked[S.id(S.w-1,y)] = 1; }
}
static void recountOpen(Sim& S){
  const uint8_t* b=S.blocked.data();
  int count=0;
  #pragma omp simd reduction(+:count)
  for (int i=0;i<S.V;++i) count+=!b[i];
  S.openCount=count;
  computeClearance(S);
  computeWallMask(S);
}
static void genWalls(Sim& S){                 /* rooms：18 房间 + 55 噪声 */
  std::fill(S.blocked.begin(), S.blocked.end(), (uint8_t)0);
  borderWalls(S);
  for (int i = 0; i < 18; i++) {
    const int rw = 5 + S.rng.irange(0, 12), rh = 3 + S.rng.irange(0, 6);
    const int x0 = 2 + S.rng.irange(0, S.w - rw - 5), y0 = 2 + S.rng.irange(0, S.h - rh - 5);
    const int doorX = x0 + 1 + S.rng.irange(0, rw - 3);
    for (int x = x0; x < x0 + rw; x++) for (int y = y0; y < y0 + rh; y++) {
      const bool edge = x == x0 || x == x0 + rw - 1 || y == y0 || y == y0 + rh - 1;
      if (edge && !(y == y0 && x >= doorX && x < doorX + 2)) S.blocked[S.id(x,y)] = 1;
    }
  }
  for (int i = 0; i < 55; i++)
    S.blocked[S.id(2 + S.rng.irange(0, S.w - 5), 2 + S.rng.irange(0, S.h - 5))] = 1;
  recountOpen(S);
}
static float nz3(float x, float f, float ph){
  return std::sin(x*f + ph) + std::sin(x*f*2.7f + ph*1.3f)*0.5f + std::sin(x*f*0.41f + ph*0.7f)*1.4f;
}
static void genExtreme(Sim& S){               /* extreme：蛇形主通道+迷宫+斑块 */
  const int W = S.w, H = S.h;
  std::fill(S.blocked.begin(), S.blocked.end(), (uint8_t)0);
  borderWalls(S);
  auto cyAt = [&](int x){ return H/2 + std::sin(x*0.075f)*H*0.26f + std::sin(x*0.028f + 2)*H*0.08f; };
  for (int x = 1; x < W - 1; x++) {
    const float cy = cyAt(x);
    float half = 3.0f + std::sin(x*0.21f)*1.3f + nz3(x, 0.16f, 1.3f)*0.8f;
    half = std::max(2.0f, std::min(6.0f, half));
    const float jag = nz3(x, 0.55f, 4.1f)*1.1f;
    for (int y = 1; y < H - 1; y++) if (std::fabs(y - cy + jag) > half) S.blocked[S.id(x,y)] = 1;
  }
  const int MX0 = 34, MX1 = 62, MY0 = 4, MY1 = H - 5, CS = 3;
  const int MW = (MX1 - MX0 + 1) / CS, MH = (MY1 - MY0 + 1) / CS;
  std::vector<uint8_t> vis(MW * MH, 0);
  auto carveC = [&](int cx, int cy){
    for (int y = MY0 + cy*CS; y < MY0 + (cy+1)*CS; y++)
      for (int x = MX0 + cx*CS; x < MX0 + (cx+1)*CS; x++) S.blocked[S.id(x,y)] = 0; };
  auto carveW = [&](int cx, int cy, int dx, int dy){
    if (dx) {
      const int xa = MX0 + std::min(cx, cx+dx)*CS + CS - 1;
      const int y0 = MY0 + cy*CS + S.rng.irange(0, 1);
      for (int y = y0; y < std::min(y0+2, MY0+(cy+1)*CS); y++) { S.blocked[S.id(xa,y)]=0; S.blocked[S.id(xa+1,y)]=0; }
    } else {
      const int ya = MY0 + std::min(cy, cy+dy)*CS + CS - 1;
      const int x0 = MX0 + cx*CS + S.rng.irange(0, 1);
      for (int x = x0; x < std::min(x0+2, MX0+(cx+1)*CS); x++) { S.blocked[S.id(x,ya)]=0; S.blocked[S.id(x,ya+1)]=0; }
    } };
  std::vector<std::array<int,2>> stk = {{0, S.rng.irange(0, MH-1)}};
  vis[stk[0][0] + stk[0][1]*MW] = 1; carveC(stk[0][0], stk[0][1]);
  while (!stk.empty()) {
    auto cur = stk.back();
    std::vector<std::array<int,4>> cand;
    if (cur[0] > 0    && !vis[(cur[0]-1) + cur[1]*MW]) cand.push_back({cur[0]-1, cur[1], 1, 0});
    if (cur[0] < MW-1 && !vis[(cur[0]+1) + cur[1]*MW]) cand.push_back({cur[0]+1, cur[1], 1, 0});
    if (cur[1] > 0    && !vis[cur[0] + (cur[1]-1)*MW]) cand.push_back({cur[0], cur[1]-1, 0, 1});
    if (cur[1] < MH-1 && !vis[cur[0] + (cur[1]+1)*MW]) cand.push_back({cur[0], cur[1]+1, 0, 1});
    if (cand.empty()) { stk.pop_back(); continue; }
    auto nx = cand[S.rng.irange(0, (int)cand.size()-1)];
    vis[nx[0] + nx[1]*MW] = 1; carveC(nx[0], nx[1]); carveW(cur[0], cur[1], nx[2], nx[3]);
    stk.push_back({nx[0], nx[1]});
  }
  for (int i = 0; i < 6; i++) {
    const int x0 = MX0 + 4 + S.rng.irange(0, MX1 - MX0 - 9);
    const int y0 = MY0 + 3 + S.rng.irange(0, MY1 - MY0 - 7);
    const float r = 2.5f + S.rng.next() * 2;
    for (int dy = -4; dy <= 4; dy++) for (int dx = -4; dx <= 4; dx++)
      if (std::sqrt((float)(dx*dx+dy*dy)) + nz3((x0+dx)*3, 0.5f, (float)i)*0.7f <= r) {
        const int xx = x0+dx, yy = y0+dy;
        if (xx>1 && xx<W-2 && yy>1 && yy<H-2) S.blocked[S.id(xx,yy)] = 0;
      }
  }
  for (int x = MX0; x <= MX1; x += 7) for (int y = MY0; y <= MY1; y++) S.blocked[S.id(x,y)] = 0;
  for (int i = 0; i < 36; i++) {
    const int x = 2 + S.rng.irange(0, W-5), y = 2 + S.rng.irange(0, H-5);
    const float r = 0.8f + S.rng.next() * 1.6f;
    for (int dy = -2; dy <= 2; dy++) for (int dx = -2; dx <= 2; dx++)
      if (dx*dx + dy*dy <= r*r) {
        const int xx = x+dx, yy = y+dy;
        if (xx>0 && yy>0 && xx<W-1 && yy<H-1) S.blocked[S.id(xx,yy)] = 1;
      }
  }
  for (int x = 1; x <= 30; x++) { const int cy = (int)cyAt(x);
    for (int dy = -2; dy <= 2; dy++) { const int yy = cy+dy; if (yy>0 && yy<H-1) S.blocked[S.id(x,yy)] = 0; } }
  for (int x = W-8; x <= W-2; x++) { const int cy = (int)cyAt(W-4);
    for (int dy = -2; dy <= 2; dy++) { const int yy = cy+dy; if (yy>0 && yy<H-1) S.blocked[S.id(x,yy)] = 0; } }
  recountOpen(S);
  S.fields[0].gx = W - 4; S.fields[0].gy = (int)cyAt(W-4);
}
static void genOpen(Sim& S){                  /* open：25 斑块 */
  std::fill(S.blocked.begin(), S.blocked.end(), (uint8_t)0);
  borderWalls(S);
  for (int i = 0; i < 25; i++) {
    const int x = 3 + S.rng.irange(0, S.w-7), y = 3 + S.rng.irange(0, S.h-7);
    const float r = 0.8f + S.rng.next() * 1.4f;
    for (int dy = -2; dy <= 2; dy++) for (int dx = -2; dx <= 2; dx++)
      if (dx*dx + dy*dy <= r*r) {
        const int xx = x+dx, yy = y+dy;
        if (xx>0 && yy>0 && xx<S.w-1 && yy<S.h-1) S.blocked[S.id(xx,yy)] = 1;
      }
  }
  recountOpen(S);
  S.fields[0].gx = S.w - 4; S.fields[0].gy = S.h / 2;
}
static void genMaze(Sim& S){                  /* maze：3×3 块 DFS 迷宫 */
  const int W = S.w, H = S.h;
  std::fill(S.blocked.begin(), S.blocked.end(), (uint8_t)0);
  borderWalls(S);
  const int CS = 3, GX0 = 2, GY0 = 2, GX1 = W - 3, GY1 = H - 3;
  const int MW = (GX1 - GX0 + 1) / CS, MH = (GY1 - GY0 + 1) / CS;
  std::vector<uint8_t> vis(MW * MH, 0);
  auto carveC = [&](int cx, int cy){
    for (int y = GY0 + cy*CS; y < GY0 + (cy+1)*CS; y++)
      for (int x = GX0 + cx*CS; x < GX0 + (cx+1)*CS; x++) S.blocked[S.id(x,y)] = 0; };
  auto carveW = [&](int cx, int cy, int dx, int dy){
    if (dx) {
      const int xa = GX0 + std::min(cx, cx+dx)*CS + CS - 1;
      const int y0 = GY0 + cy*CS + S.rng.irange(0, 1);
      for (int y = y0; y < std::min(y0+2, GY0+(cy+1)*CS); y++) { S.blocked[S.id(xa,y)]=0; S.blocked[S.id(xa+1,y)]=0; }
    } else {
      const int ya = GY0 + std::min(cy, cy+dy)*CS + CS - 1;
      const int x0 = GX0 + cx*CS + S.rng.irange(0, 1);
      for (int x = x0; x < std::min(x0+2, GX0+(cx+1)*CS); x++) { S.blocked[S.id(x,ya)]=0; S.blocked[S.id(x,ya+1)]=0; }
    } };
  std::vector<std::array<int,2>> stk = {{0, 0}};
  vis[0] = 1; carveC(0, 0);
  while (!stk.empty()) {
    auto cur = stk.back();
    std::vector<std::array<int,4>> cand;
    if (cur[0] > 0    && !vis[(cur[0]-1) + cur[1]*MW]) cand.push_back({cur[0]-1, cur[1], 1, 0});
    if (cur[0] < MW-1 && !vis[(cur[0]+1) + cur[1]*MW]) cand.push_back({cur[0]+1, cur[1], 1, 0});
    if (cur[1] > 0    && !vis[cur[0] + (cur[1]-1)*MW]) cand.push_back({cur[0], cur[1]-1, 0, 1});
    if (cur[1] < MH-1 && !vis[cur[0] + (cur[1]+1)*MW]) cand.push_back({cur[0], cur[1]+1, 0, 1});
    if (cand.empty()) { stk.pop_back(); continue; }
    auto nx = cand[S.rng.irange(0, (int)cand.size()-1)];
    vis[nx[0] + nx[1]*MW] = 1; carveC(nx[0], nx[1]); carveW(cur[0], cur[1], nx[2], nx[3]);
    stk.push_back({nx[0], nx[1]});
  }
  for (int x = GX0 + 2; x <= GX1; x += 9) for (int y = GY0; y <= GY1; y++) S.blocked[S.id(x,y)] = 0;
  for (int x = GX1 - 5; x <= GX1; x++)
    for (int y = H/2 - 3; y <= H/2 + 3; y++) S.blocked[S.id(x,y)] = 0;
  recountOpen(S);
  S.fields[0].gx = W - 4; S.fields[0].gy = H / 2;
}

static void resizeMap(Sim& S, int nw, int nh){
  if (S.w == nw && S.h == nh && !S.blocked.empty()) return;
  S.w = nw; S.h = nh; S.V = nw * nh;
  S.blocked.assign(S.V, 0);
  S.clearance.assign(S.V, 1);
  S.wallMask.assign(S.V, 0);
  S.maskReady=false;
  S.grid.assign(S.V, {0, 0, 0});
  S.activeCells.clear();
  S.agentCell.clear();
  for (int i=0;i<MAX_FIELDS;++i) {
    S.fields[i]=Field{};
    if (i<S.nFields) S.fields[i].prepare(S.V);
  }
}

static void genMegaMultiObstacles(Sim& S){      /* mega30x：36倍超大地图 (576×324，18.6万格) 多障碍网络 */
  const int W = S.w, H = S.h;
  std::fill(S.blocked.begin(), S.blocked.end(), (uint8_t)0);
  borderWalls(S);

  // 1. 散布 120 个复杂房间网络（带有错位门洞，形成房中房）
  for (int i = 0; i < 120; i++) {
    const int rw = 12 + S.rng.irange(0, 24);
    const int rh = 8 + S.rng.irange(0, 16);
    const int x0 = 4 + S.rng.irange(0, W - rw - 10);
    const int y0 = 4 + S.rng.irange(0, H - rh - 10);
    const int doorX = x0 + 2 + S.rng.irange(0, std::max(1, rw - 5));
    const int doorY = y0 + 2 + S.rng.irange(0, std::max(1, rh - 5));
    for (int x = x0; x < x0 + rw; x++) {
      for (int y = y0; y < y0 + rh; y++) {
        const bool edge = (x == x0 || x == x0 + rw - 1 || y == y0 || y == y0 + rh - 1);
        const bool isDoor1 = (y == y0 && (x >= doorX && x <= doorX + 3));
        const bool isDoor2 = (x == x0 && (y >= doorY && y <= doorY + 3));
        if (edge && !isDoor1 && !isDoor2) {
          S.blocked[S.id(x, y)] = 1;
        }
      }
    }
  }

  // 2. 在中央布置 2 个巨型迷宫群（复杂隘口与多支路拐角）
  const int CS = 4;
  for (int m = 0; m < 2; m++) {
    const int MX0 = 120 + m * 180, MX1 = MX0 + 110;
    const int MY0 = 35 + m * 130, MY1 = MY0 + 100;
    const int MW = (MX1 - MX0 + 1) / CS, MH = (MY1 - MY0 + 1) / CS;
    std::vector<uint8_t> vis(MW * MH, 0);
    auto carveC = [&](int cx, int cy){
      for (int y = MY0 + cy*CS; y < MY0 + (cy+1)*CS; y++)
        for (int x = MX0 + cx*CS; x < MX0 + (cx+1)*CS; x++) S.blocked[S.id(x,y)] = 0;
    };
    auto carveW = [&](int cx, int cy, int dx, int dy){
      if (dx) {
        const int xa = MX0 + std::min(cx, cx+dx)*CS + CS - 1;
        const int y0 = MY0 + cy*CS + 1;
        for (int y = y0; y <= y0 + 2; y++) { S.blocked[S.id(xa,y)]=0; S.blocked[S.id(xa+1,y)]=0; }
      } else {
        const int ya = MY0 + std::min(cy, cy+dy)*CS + CS - 1;
        const int x0 = MX0 + cx*CS + 1;
        for (int x = x0; x <= x0 + 2; x++) { S.blocked[S.id(x,ya)]=0; S.blocked[S.id(x,ya+1)]=0; }
      }
    };
    std::vector<std::array<int,2>> stk = {{0, 0}};
    vis[0] = 1; carveC(0, 0);
    while (!stk.empty()) {
      auto cur = stk.back();
      std::vector<std::array<int,4>> cand;
      if (cur[0] > 0    && !vis[(cur[0]-1) + cur[1]*MW]) cand.push_back({cur[0]-1, cur[1], 1, 0});
      if (cur[0] < MW-1 && !vis[(cur[0]+1) + cur[1]*MW]) cand.push_back({cur[0]+1, cur[1], 1, 0});
      if (cur[1] > 0    && !vis[cur[0] + (cur[1]-1)*MW]) cand.push_back({cur[0], cur[1]-1, 0, 1});
      if (cur[1] < MH-1 && !vis[cur[0] + (cur[1]+1)*MW]) cand.push_back({cur[0], cur[1]+1, 0, 1});
      if (cand.empty()) { stk.pop_back(); continue; }
      auto nx = cand[S.rng.irange(0, (int)cand.size()-1)];
      vis[nx[0] + nx[1]*MW] = 1; carveC(nx[0], nx[1]); carveW(cur[0], cur[1], nx[2], nx[3]);
      stk.push_back({nx[0], nx[1]});
    }
  }

  // 3. 散布 800 个柱状阵列与圆形障碍斑块（极高障碍密度）
  for (int i = 0; i < 800; i++) {
    const int cx = 8 + S.rng.irange(0, W - 16);
    const int cy = 8 + S.rng.irange(0, H - 16);
    const float r = 1.2f + S.rng.next() * 2.2f;
    for (int dy = -3; dy <= 3; dy++) {
      for (int dx = -3; dx <= 3; dx++) {
        if (dx*dx + dy*dy <= r*r) {
          const int xx = cx + dx, yy = cy + dy;
          if (xx > 2 && xx < W - 2 && yy > 2 && yy < H - 2) {
            S.blocked[S.id(xx, yy)] = 1;
          }
        }
      }
    }
  }

  // 4. 开辟宽阔的多重迂回大走廊干道（为 5w 粒子提供丰富绕流支线）
  const int yMain[3] = { H / 4, H / 2, 3 * H / 4 };
  for (int ym : yMain) {
    for (int x = 6; x < W - 6; x++) {
      for (int dy = -3; dy <= 3; dy++) {
        S.blocked[S.id(x, ym + dy)] = 0;
      }
    }
  }
  const int xMain[4] = { W / 5, 2 * W / 5, 3 * W / 5, 4 * W / 5 };
  for (int xm : xMain) {
    for (int y = 6; y < H - 6; y++) {
      for (int dx = -3; dx <= 3; dx++) {
        S.blocked[S.id(xm + dx, y)] = 0;
      }
    }
  }

  // 5. 确保终点区宽广开阔
  const int gx = W - 18, gy = H / 2;
  for (int dy = -8; dy <= 8; dy++) {
    for (int dx = -8; dx <= 8; dx++) {
      const int xx = gx + dx, yy = gy + dy;
      if (xx > 0 && xx < W - 1 && yy > 0 && yy < H - 1) {
        S.blocked[S.id(xx, yy)] = 0;
      }
    }
  }

  recountOpen(S);
  S.fields[0].gx = gx;
  S.fields[0].gy = gy;
}

static void genUltra600xMap(Sim& S) {      /* ultra600x：20倍于mega30x (2560×1440，368.6万格)，障碍物占比严格 41.68% */
  const int W = S.w, H = S.h;
  std::fill(S.blocked.begin(), S.blocked.end(), (uint8_t)0);
  borderWalls(S);

  // 1. 铺设宏观骨干公路网络 (Skeleton Highways)
  const int numXHighways = 12;
  for (int i = 1; i <= numXHighways; i++) {
    int xm = (W * i) / (numXHighways + 1);
    for (int y = 4; y < H - 4; y++) {
      for (int dx = -4; dx <= 4; dx++) {
        S.blocked[S.id(xm + dx, y)] = 0;
      }
    }
  }

  const int numYHighways = 8;
  for (int j = 1; j <= numYHighways; j++) {
    int ym = (H * j) / (numYHighways + 1);
    for (int x = 4; x < W - 4; x++) {
      for (int dy = -4; dy <= 4; dy++) {
        S.blocked[S.id(x, ym + dy)] = 0;
      }
    }
  }

  // 终点大广场 (位于东侧中央偏右)
  const int gx = W - 60, gy = H / 2;
  for (int dy = -30; dy <= 30; dy++) {
    for (int dx = -30; dx <= 30; dx++) {
      if (dx*dx + dy*dy <= 30*30) {
        int xx = gx + dx, yy = gy + dy;
        if (xx > 2 && xx < W - 2 && yy > 2 && yy < H - 2) {
          S.blocked[S.id(xx, yy)] = 0;
        }
      }
    }
  }

  // 2. 街区矩阵填充 (City Blocks)：先布设大型复合建筑与柱状阵列
  for (int i = 0; i <= numXHighways; i++) {
    int x0 = (i == 0) ? 6 : ((W * i) / (numXHighways + 1) + 6);
    int x1 = (i == numXHighways) ? (W - 6) : ((W * (i + 1)) / (numXHighways + 1) - 6);
    if (x1 - x0 < 30) continue;

    for (int j = 0; j <= numYHighways; j++) {
      int y0 = (j == 0) ? 6 : ((H * j) / (numYHighways + 1) + 6);
      int y1 = (j == numYHighways) ? (H - 6) : ((H * (j + 1)) / (numYHighways + 1) - 6);
      if (y1 - y0 < 30) continue;

      int bw = x1 - x0, bh = y1 - y0;
      int type = (i * 7 + j * 13) % 4;

      if (type == 0) {
        // 蜂窝密集柱群 (高密度网格阵列，通道宽 3~4，柱体宽 4~5)
        int psize = 4;
        int step = 7;
        for (int bx = x0 + 3; bx + psize < x1 - 3; bx += step) {
          for (int by = y0 + 3; by + psize < y1 - 3; by += step) {
            for (int px = 0; px < psize; px++) {
              for (int py = 0; py < psize; py++) {
                S.blocked[S.id(bx + px, by + py)] = 1;
              }
            }
          }
        }
      } else if (type == 1) {
        // 复合多层回廊建筑群 (3~4 层嵌套回廊，宽通道多门洞)
        int cx = (x0 + x1) / 2, cy = (y0 + y1) / 2;
        int maxR = std::min(bw, bh) / 2 - 4;
        for (int ringR = 12; ringR <= maxR; ringR += 14) {
          int rx0 = cx - ringR * bw / std::max(bw, bh);
          int rx1 = cx + ringR * bw / std::max(bw, bh);
          int ry0 = cy - ringR * bh / std::max(bw, bh);
          int ry1 = cy + ringR * bh / std::max(bw, bh);
          if (rx0 < x0 + 3 || rx1 > x1 - 3 || ry0 < y0 + 3 || ry1 > y1 - 3) continue;

          int wallThick = 3;
          for (int x = rx0; x <= rx1; x++) {
            for (int t = 0; t < wallThick; t++) {
              if (std::abs(x - cx) > 4 && std::abs(x - (rx0 + 12)) > 3 && std::abs(x - (rx1 - 12)) > 3) {
                S.blocked[S.id(x, ry0 + t)] = 1;
                S.blocked[S.id(x, ry1 - t)] = 1;
              }
            }
          }
          for (int y = ry0; y <= ry1; y++) {
            for (int t = 0; t < wallThick; t++) {
              if (std::abs(y - cy) > 4 && std::abs(y - (ry0 + 10)) > 3 && std::abs(y - (ry1 - 10)) > 3) {
                S.blocked[S.id(rx0 + t, y)] = 1;
                S.blocked[S.id(rx1 - t, y)] = 1;
              }
            }
          }
        }
      } else if (type == 2) {
        // 大厦摩天楼街区 (密集楼宇阵列 + 宽十字走廊)
        int cols = 3, rows = 3;
        int cellW = bw / cols, cellH = bh / rows;
        for (int c = 0; c < cols; c++) {
          for (int r = 0; r < rows; r++) {
            int bx = x0 + c * cellW + 3;
            int by = y0 + r * cellH + 3;
            int curW = cellW - 6;
            int curH = cellH - 6;
            if (curW > 8 && curH > 8) {
              for (int y = by; y < by + curH; y++) {
                for (int x = bx; x < bx + curW; x++) {
                  S.blocked[S.id(x, y)] = 1;
                }
              }
              int mx = bx + curW / 2, my = by + curH / 2;
              for (int y = by; y < by + curH; y++) {
                for (int d = -1; d <= 1; d++) S.blocked[S.id(mx + d, y)] = 0;
              }
              for (int x = bx; x < bx + curW; x++) {
                for (int d = -1; d <= 1; d++) S.blocked[S.id(x, my + d)] = 0;
              }
            }
          }
        }
      } else {
        // 弧形回音壁与迷宫石阵
        int cx = (x0 + x1) / 2, cy = (y0 + y1) / 2;
        int radMax = std::min(bw, bh) / 2 - 5;
        for (int rad = 10; rad <= radMax; rad += 12) {
          for (int dy = -rad; dy <= rad; dy++) {
            for (int dx = -rad; dx <= rad; dx++) {
              int d2 = dx*dx + dy*dy;
              if (d2 <= rad*rad && d2 >= (rad - 3)*(rad - 3)) {
                if (std::abs(dx) > 3 && std::abs(dy) > 3) {
                  int xx = cx + dx, yy = cy + dy;
                  if (xx > x0 + 2 && xx < x1 - 2 && yy > y0 + 2 && yy < y1 - 2) {
                    S.blocked[S.id(xx, yy)] = 1;
                  }
                }
              }
            }
          }
        }
      }
    }
  }

  // 3. 街区内部补强柱群与多尺度障碍簇，直奔 42% 阻挡率
  int extraClusters = 27000;
  for (int k = 0; k < extraClusters; k++) {
    int cx = 8 + S.rng.irange(0, W - 16);
    int cy = 8 + S.rng.irange(0, H - 16);
    int sz = 3 + S.rng.irange(0, 5);
    int distGoalSq = (cx - gx)*(cx - gx) + (cy - gy)*(cy - gy);
    if (distGoalSq < 45 * 45) continue;
    for (int dy = 0; dy < sz; dy++) {
      for (int dx = 0; dx < sz; dx++) {
        int xx = cx + dx, yy = cy + dy;
        if (xx > 2 && xx < W - 2 && yy > 2 && yy < H - 2) {
          S.blocked[S.id(xx, yy)] = 1;
        }
      }
    }
  }

  // 重新打通主骨架公路，确保绝对主干通畅
  for (int i = 1; i <= numXHighways; i++) {
    int xm = (W * i) / (numXHighways + 1);
    for (int y = 4; y < H - 4; y++) {
      for (int dx = -3; dx <= 3; dx++) {
        S.blocked[S.id(xm + dx, y)] = 0;
      }
    }
  }
  for (int j = 1; j <= numYHighways; j++) {
    int ym = (H * j) / (numYHighways + 1);
    for (int x = 4; x < W - 4; x++) {
      for (int dy = -3; dy <= 3; dy++) {
        S.blocked[S.id(x, ym + dy)] = 0;
      }
    }
  }
  // 打通连向终点广场的直线通道
  for (int x = 4; x < W - 4; x++) {
    for (int dy = -4; dy <= 4; dy++) {
      S.blocked[S.id(x, gy + dy)] = 0;
    }
  }
  for (int dy = -25; dy <= 25; dy++) {
    for (int dx = -25; dx <= 25; dx++) {
      if (dx*dx + dy*dy <= 25*25) {
        S.blocked[S.id(gx + dx, gy + dy)] = 0;
      }
    }
  }

  // 4. 终点泛洪连通性校验与孤岛死腔填实 (Dead-end Floodfill & Infill)
  std::vector<uint8_t> reachable(S.V, 0);
  std::vector<int> q;
  q.reserve(S.V);
  int goalId = S.id(gx, gy);
  reachable[goalId] = 1;
  q.push_back(goalId);

  int head = 0;
  while (head < (int)q.size()) {
    int cur = q[head++];
    int cx = cur % W, cy = cur / W;
    const int dx[4] = {1, -1, 0, 0};
    const int dy[4] = {0, 0, 1, -1};
    for (int dir = 0; dir < 4; dir++) {
      int nx = cx + dx[dir], ny = cy + dy[dir];
      if (nx >= 0 && nx < W && ny >= 0 && ny < H) {
        int nid = ny * W + nx;
        if (!S.blocked[nid] && !reachable[nid]) {
          reachable[nid] = 1;
          q.push_back(nid);
        }
      }
    }
  }

  // 将所有不可达的空地填实为障碍物
  for (int i = 0; i < S.V; i++) {
    if (!S.blocked[i] && !reachable[i]) {
      S.blocked[i] = 1;
    }
  }

  // 5. 阻挡率精密校准闭环 (Calibrator to strictly lock 41.68%)
  const float targetRatio = 0.4168f;
  const int targetBlocked = std::round(S.V * targetRatio);
  int curBlocked = 0;
  for (int i = 0; i < S.V; i++) {
    if (S.blocked[i]) curBlocked++;
  }

  // 若障碍物不足，在开阔区域补放微型点阵
  for (int pass = 0; pass < 5 && curBlocked < targetBlocked; pass++) {
    int step = 3 + pass;
    for (int y = 12 + pass; y < H - 12 && curBlocked < targetBlocked; y += step) {
      for (int x = 12 + pass; x < W - 12 && curBlocked < targetBlocked; x += step) {
        int id = y * W + x;
        if (!S.blocked[id] && reachable[id]) {
          int openNeighbors = 0;
          for (int dy = -1; dy <= 1; dy++) {
            for (int dx = -1; dx <= 1; dx++) {
              if (dx != 0 || dy != 0) {
                if (!S.blocked[(y + dy)*W + (x + dx)]) openNeighbors++;
              }
            }
          }
          if (openNeighbors >= 7) {
            S.blocked[id] = 1;
            curBlocked++;
          }
        }
      }
    }
  }

  // 若障碍物过多，沿阻挡外边缘以连通邻居安全侵蚀
  for (int pass = 0; pass < 5 && curBlocked > targetBlocked; pass++) {
    for (int y = 12; y < H - 12 && curBlocked > targetBlocked; y++) {
      for (int x = 12; x < W - 12 && curBlocked > targetBlocked; x++) {
        int id = y * W + x;
        if (S.blocked[id]) {
          bool nearReachable = false;
          if (x > 0 && reachable[id - 1]) nearReachable = true;
          if (x < W - 1 && reachable[id + 1]) nearReachable = true;
          if (y > 0 && reachable[id - W]) nearReachable = true;
          if (y < H - 1 && reachable[id + W]) nearReachable = true;
          if (nearReachable) {
            S.blocked[id] = 0;
            reachable[id] = 1;
            curBlocked--;
          }
        }
      }
    }
  }

  recountOpen(S);
  S.fields[0].gx = gx;
  S.fields[0].gy = gy;
}

static int findOpen(Sim& S, Field& F, int cx, int cy, int r){
  for (int rad = 0; rad <= r; rad++)
    for (int dy = -rad; dy <= rad; dy++) for (int dx = -rad; dx <= rad; dx++) {
      if (std::max(std::abs(dx), std::abs(dy)) != rad) continue;
      const int x = cx + dx, y = cy + dy;
      if (!S.inb(x, y)) continue;
      const int v = S.id(x, y);
      if (!S.blocked[v] && F.dist[v] < IINF) return v;
    }
  return -1;
}

/* 连续圆盘-AABB网格障碍极速解穿透（预烘焙 8-bit WallMask + 零开方一维标量限幅）
   数学上严格保证实体不穿透任何障碍物，且圆心与障碍物边界保持 >= skinRadius (0.22) 净空 */
static inline void resolveAgentWallCollision(Sim& S, Agent& a, float skinRadius = 0.22f) {
  int cx = S.clampC(a.x), cy = S.clampR(a.y);
  int cId = S.id(cx, cy);

  // 1. 若实体处于障碍物内部（动态刷墙或强挤），立即沿最近开阔格弹出
  if (__builtin_expect(S.blocked[cId], 0)) {
    int v = findOpen(S, S.fields[a.field], cx, cy, 16);
    if (v >= 0) {
      a.x = (float)(v % S.w) + 0.5f;
      a.y = (float)(v / S.w) + 0.5f;
      a.vx = a.vy = a.v = 0.f;
    }
    return;
  }

  // 2. 几何快跳：若四周完全无墙（mask == 0），单周期瞬时跳过！
  if (S.wallMask.empty()) return;
  const uint8_t mask = S.wallMask[cId];
  if (__builtin_expect(mask == 0, 1)) {
    return;
  }

  const float fcx = (float)cx;
  const float fcy = (float)cy;

  // 3. 正交 4 邻域推挤：纯单周期标量限幅（零开方、零除法，由 FPU 单周期 vmaxss/vminss 指令完成）
  if (mask & 1) a.x = std::max(a.x, fcx + skinRadius);
  if (mask & 2) a.x = std::min(a.x, fcx + 1.0f - skinRadius);
  if (mask & 4) a.y = std::max(a.y, fcy + skinRadius);
  if (mask & 8) a.y = std::min(a.y, fcy + 1.0f - skinRadius);

  // 4. 暴露凸外角检测：仅在 mask 包含暴露凸外角时执行 (发生概率 < 0.1%)
  if (__builtin_expect(mask >= 16, 0)) {
    const float skinR2 = skinRadius * skinRadius;

    // 左下凸角 (fcx, fcy)
    if (mask & 16) {
      float dx = a.x - fcx, dy = a.y - fcy;
      if (dx < skinRadius && dy < skinRadius) {
        float d2 = dx * dx + dy * dy;
        if (d2 < skinR2 && d2 > 1e-6f) {
          float invD = fast_inv_sqrt(d2);
          float scale = skinRadius * invD - 1.0f;
          a.x += dx * scale; a.y += dy * scale;
        }
      }
    }
    // 右下凸角 (fcx + 1, fcy)
    if (mask & 32) {
      float dx = a.x - (fcx + 1.0f), dy = a.y - fcy;
      if (dx > -skinRadius && dy < skinRadius) {
        float d2 = dx * dx + dy * dy;
        if (d2 < skinR2 && d2 > 1e-6f) {
          float invD = fast_inv_sqrt(d2);
          float scale = skinRadius * invD - 1.0f;
          a.x += dx * scale; a.y += dy * scale;
        }
      }
    }
    // 左上凸角 (fcx, fcy + 1)
    if (mask & 64) {
      float dx = a.x - fcx, dy = a.y - (fcy + 1.0f);
      if (dx < skinRadius && dy > -skinRadius) {
        float d2 = dx * dx + dy * dy;
        if (d2 < skinR2 && d2 > 1e-6f) {
          float invD = fast_inv_sqrt(d2);
          float scale = skinRadius * invD - 1.0f;
          a.x += dx * scale; a.y += dy * scale;
        }
      }
    }
    // 右上凸角 (fcx + 1, fcy + 1)
    if (mask & 128) {
      float dx = a.x - (fcx + 1.0f), dy = a.y - (fcy + 1.0f);
      if (dx > -skinRadius && dy > -skinRadius) {
        float d2 = dx * dx + dy * dy;
        if (d2 < skinR2 && d2 > 1e-6f) {
          float invD = fast_inv_sqrt(d2);
          float scale = skinRadius * invD - 1.0f;
          a.x += dx * scale; a.y += dy * scale;
        }
      }
    }
  }

  a.x = std::max(0.6f, std::min((float)S.w - 0.6f, a.x));
  a.y = std::max(0.6f, std::min((float)S.h - 0.6f, a.y));
}

/* ==================== 个体步进 ==================== */
static float progOf(const Agent& a, const Corridor& c){
  if (c.axis == 0) {
    return c.dir > 0 ? a.x - (float)c.x0 : (float)c.x1 + 1.0f - a.x;
  } else if (c.axis == 1) {
    return c.dir > 0 ? a.y - (float)c.y0 : (float)c.y1 + 1.0f - a.y;
  } else {
    const float p = (a.x - c.sx) * c.dx + (a.y - c.sy) * c.dy;
    return std::max(0.0f, p);
  }
}

/* 双线性流场采样：消除 8 邻域离散格子中心引力导致的锯齿跳折与上下乱跑 */
static inline void sampleFieldBilinear(const Sim& S, const Field& F, float x, float y, float& outDx, float& outDy){
  const float fx = x - 0.5f, fy = y - 0.5f;
  const int x0 = (int)std::floor(fx), y0 = (int)std::floor(fy);
  const int x1 = x0 + 1, y1 = y0 + 1;
  const float tx = fx - (float)x0, ty = fy - (float)y0;

  const float w00 = (1.f - tx) * (1.f - ty);
  const float w10 = tx * (1.f - ty);
  const float w01 = (1.f - tx) * ty;
  const float w11 = tx * ty;

  /* 安全内区快速通道（95%+ 场景命中）：若 4 角完全在地图边界内，消除循环与数组栈分配 */
  if (x0 >= 0 && x1 < S.w && y0 >= 0 && y1 < S.h) {
    const int r0 = y0 * S.w, r1 = y1 * S.w;
    const int v00 = r0 + x0, v10 = r0 + x1;
    const int v01 = r1 + x0, v11 = r1 + x1;

    /* 极速零分支几何快跳：若净空>=2，几何定理保证4角均非障碍且在场内，直接执行全速FMA插值 */
    if (S.clearance[v00] >= 2) {
      outDx = F.dirX[v00] * w00 + F.dirX[v10] * w10 + F.dirX[v01] * w01 + F.dirX[v11] * w11;
      outDy = F.dirY[v00] * w00 + F.dirY[v10] * w10 + F.dirY[v01] * w01 + F.dirY[v11] * w11;
      return;
    }

    // Invalid corners have a zero direction and the sentinel cost.
    // Only the renormalization denominator needs the validity mask.
    const float sumW=(F.cost[v00]<1e9f ? w00 : 0.f)+(F.cost[v10]<1e9f ? w10 : 0.f)
                    +(F.cost[v01]<1e9f ? w01 : 0.f)+(F.cost[v11]<1e9f ? w11 : 0.f);

    if (sumW > 1e-4f) {
      const float invW = 1.0f / sumW;
      outDx = (F.dirX[v00] * w00 + F.dirX[v10] * w10 + F.dirX[v01] * w01 + F.dirX[v11] * w11) * invW;
      outDy = (F.dirY[v00] * w00 + F.dirY[v10] * w10 + F.dirY[v01] * w01 + F.dirY[v11] * w11) * invW;
      return;
    }
  } else {
    /* 边缘保底慢速通道 */
    float sx = 0.f, sy = 0.f, sumW = 0.f;
    const int xs[4] = {x0, x1, x0, x1};
    const int ys[4] = {y0, y0, y1, y1};
    const float ws[4] = {w00, w10, w01, w11};

    for (int k = 0; k < 4; k++) {
      const int cx = xs[k], cy = ys[k];
      if (cx < 0 || cy < 0 || cx >= S.w || cy >= S.h) continue;
      const int v = cy * S.w + cx;
      if (S.blocked[v] || F.dist[v] >= IINF) continue;
      const float w = ws[k];
      sx += F.dirX[v] * w;
      sy += F.dirY[v] * w;
      sumW += w;
    }

    if (sumW > 1e-4f) {
      const float invW = 1.0f / sumW;
      outDx = sx * invW;
      outDy = sy * invW;
      return;
    }
  }

  const int cv = S.id(S.clampC(x), S.clampR(y));
  outDx = F.dirX[cv];
  outDy = F.dirY[cv];
}

static void fieldStep(Sim& S, Field& F, Agent& a, float ft, float mul){
  const int cx = S.clampC(a.x), cy = S.clampR(a.y);

  /* 建造防困自解脱：若粒子恰好被新建造的阻挡物压在体内，立即向最近的开阔格脱困 */
  if (S.blocked[S.id(cx, cy)]) {
    int bestV = -1; float bestDist = 1e9f;
    for (int dy = -1; dy <= 1; dy++) {
      for (int dx = -1; dx <= 1; dx++) {
        const int nx = cx + dx, ny = cy + dy;
        if (!S.inb(nx, ny)) continue;
        const int v = S.id(nx, ny);
        if (!S.blocked[v]) {
          const float d2 = (float)(dx*dx + dy*dy);
          if (d2 < bestDist) { bestDist = d2; bestV = v; }
        }
      }
    }
    if (bestV >= 0) {
      a.x = (float)(bestV % S.w) + 0.5f;
      a.y = (float)(bestV / S.w) + 0.5f;
      a.vx = a.vy = 0.f;
      return;
    }
  }

  float dx = 0.f, dy = 0.f;
  sampleFieldBilinear(S, F, a.x, a.y, dx, dy);

  /* 黄金优化：曲率动态前瞻门控 (Curvature-Gated Dynamic Lookahead)
     若流道平直（曲率接近0）且远离障碍物（clearance >= 3），二次前瞻采样与当前方向完全一致。
     仅在曲率突变、转向拐角或近墙受限时激活昂贵的二次双线性插值采样与射线步进探测 */
  const float dlen2 = dx * dx + dy * dy;
  if (dlen2 > 1e-4f) {
    const uint8_t curClear = S.clearance[S.id(cx, cy)];
    bool flat=false;
    if (curClear>=3) {
      const int ahead=S.id(S.clampC(a.x+dx*1.20f),S.clampR(a.y+dy*1.20f));
      flat=dx*F.dirX[ahead]+dy*F.dirY[ahead]>0.96f;
    }
    if (!flat) {
      float lookDist=1.20f;
      // Clearance 2 guarantees both of the first two probes (distance
      // 0.4 and 0.8) are in the unobstructed 3x3 region.
      if (curClear<3) {
        for (int k=(curClear==2 ? 3 : 1);k<=3;++k) {
          const float px=a.x+dx*(0.40f*k),py=a.y+dy*(0.40f*k);
          if (S.blocked[S.id(S.clampC(px),S.clampR(py))]) {
            lookDist=0.40f*(k-1);
            break;
          }
        }
      }
      if (lookDist >= 0.40f) {
        float fdx = 0.f, fdy = 0.f;
        sampleFieldBilinear(S, F, a.x + dx * lookDist, a.y + dy * lookDist, fdx, fdy);
        if (fdx*fdx + fdy*fdy > 1e-4f) {
          dx = dx * 0.70f + fdx * 0.30f;
          dy = dy * 0.70f + fdy * 0.30f;
        }
      }
    }
  }

  /* 黄金优化：主流向 1D 拥挤度剪枝门控 (Main-Flow 1D Congestion Pruning)
     当且仅当当前格或主流向前方 1D 网格存在聚集 (count > 1) 时，才评估横向展宽分流。
     在 80%+ 的稀疏开阔区直接短路，消除 4 次离散网格访存与投影计算 */
  const int curCellId = S.id(cx, cy);
  const bool mayHaveCongestion = (S.grid[curCellId].count > 1) ||
                                 (S.grid[S.id(S.clampC(a.x + dx), S.clampR(a.y + dy))].count > 1);
  if (mayHaveCongestion && F.cost[curCellId] >= 3.5f) {
    const float occL = cx > 0 ? S.getOcc(S.id(cx - 1, cy)) : 0.f;
    const float occR = cx + 1 < S.w ? S.getOcc(S.id(cx + 1, cy)) : 0.f;
    const float occU = cy > 0 ? S.getOcc(S.id(cx, cy - 1)) : 0.f;
    const float occD = cy + 1 < S.h ? S.getOcc(S.id(cx, cy + 1)) : 0.f;
    const float gradX = (occL - occR) * 0.08f * mul;
    const float gradY = (occU - occD) * 0.08f * mul;
    const float normX = -dy, normY = dx;
    const float latGrad = gradX * normX + gradY * normY;
    dx += normX * latGrad;
    dy += normY * latGrad;
  }

  /* 黄金优化：代数化简消除除法与 std::sqrt */
  const float curLen2 = dx * dx + dy * dy;
  if (curLen2 < 1e-10f) return;
  const float invCurLen = fast_inv_sqrt(curLen2);
  dx *= invCurLen; dy *= invCurLen;

  /* 近终点强向心引力吸入：直接指向终点格中心，消除双线性插值速度衰减与门前徘徊 */
  if (F.cost[cx + cy * S.w] < 3.0f && F.gx >= 0) {
    const float toGx = (F.gx + 0.5f) - a.x;
    const float toGy = (F.gy + 0.5f) - a.y;
    const float toGlen2 = toGx * toGx + toGy * toGy;
    if (toGlen2 > 1e-8f) {
      const float invGlen = fast_inv_sqrt(toGlen2);
      dx = toGx * invGlen;
      dy = toGy * invGlen;
    }
  }

  /* 切向平滑避障：前向碰撞探测并沿切线投影，避免折线跳跃 */
  auto isBlocked = [&](float px, float py) {
    return S.blocked[S.id(S.clampC(px), S.clampR(py))];
  };

  /* 自由人性化拥挤感应与两翼流线自适应分流 (Human-like Congestion Detour - 纳秒级极速流水线) */
  bool didAvoid = false;
  const uint8_t curClear = S.clearance[S.id(cx, cy)];
  const float curCost = F.cost[cx + cy * S.w];

  /* 仅在通道开阔 (clearance >= 2) 且远离终点核心区 (cost >= 3.5) 时允许横向分流 */
  if (curClear >= 2 && curCost >= 3.5f) {
    if (a.detourTimer > 0 && a.detourSign != 0) {
      /* 偏航惯性保持期：直接复用既定流线，零额外内存访存，消除左右高频晃荡与CPU颠簸 */
      a.detourTimer--;
      const float sign = (float)a.detourSign;
      // 30° 流线倾角：cos30°=0.866025, sin30°=0.5
      const float steerX = dx * 0.866025f - dy * (0.500000f * sign);
      const float steerY = dx * (0.500000f * sign) + dy * 0.866025f;
      dx = dx * 0.45f + steerX * 0.55f;
      dy = dy * 0.45f + steerY * 0.55f;
      const float ldet2 = dx * dx + dy * dy;
      if (ldet2 > 1e-8f) {
        const float invLdet = fast_inv_sqrt(ldet2);
        dx *= invLdet; dy *= invLdet;
      }
      didAvoid = true;
    } else {
      a.detourSign = 0;
      a.detourTimer = 0;

      // Avoid a random forward-bin lookup unless the actor is slowing.
      int fCell=0;
      float fOcc=0.f;
      if (a.v<a.speed*0.60f) {
        fCell=S.id(S.clampC(a.x+dx*1.20f),S.clampR(a.y+dy*1.20f));
        fOcc=S.getOcc(fCell);
      }
      if (fOcc>=3.0f && !S.blocked[fCell]) {
        /* 前方受阻且减速，计算左右两翼 30° 自然流线斜切候选方向 */
        const float lx = dx * 0.866025f - dy * 0.500000f, ly = dx * 0.500000f + dy * 0.866025f;
        const float rx = dx * 0.866025f + dy * 0.500000f, ry = -dx * 0.500000f + dy * 0.866025f;

        const float probeSide = 1.35f;
        const int lCell = S.id(S.clampC(a.x + lx * probeSide), S.clampR(a.y + ly * probeSide));
        const int rCell = S.id(S.clampC(a.x + rx * probeSide), S.clampR(a.y + ry * probeSide));

        const bool lValid = !S.blocked[lCell] && F.dist[lCell] < IINF;
        const bool rValid = !S.blocked[rCell] && F.dist[rCell] < IINF;

        float lImp = 1e4f, rImp = 1e4f;
        if (lValid) {
          const float oL = S.getOcc(lCell);
          const float penL = oL * 1.2f + (oL > 2.0f ? (oL - 2.0f) * (oL - 2.0f) * 1.5f : 0.f);
          lImp = F.cost[lCell] + penL;
        }
        if (rValid) {
          const float oR = S.getOcc(rCell);
          const float penR = oR * 1.2f + (oR > 2.0f ? (oR - 2.0f) * (oR - 2.0f) * 1.5f : 0.f);
          rImp = F.cost[rCell] + penR;
        }

        int chosenSign = 0;
        if (lValid || rValid) {
          /* 个体特征散列微扰，打破宏观对称一致性，自然两翼羽状分流 */
          const float jitter = (((uint32_t)(a.spawnTick * 2654435761u + S.tick * 7u) & 0xFF) * (1.0f / 255.0f) - 0.5f) * 0.40f;
          const float diff = (rImp - lImp) + jitter;
          if (diff > 0.05f && lValid) chosenSign = 1;
          else if (diff < -0.05f && rValid) chosenSign = -1;
          else chosenSign = (lValid && !rValid) ? 1 : ((rValid && !lValid) ? -1 : (jitter >= 0.f ? 1 : -1));
        }

        /* 李雅普诺夫势能弱单调性硬守卫：严禁逆坡反向爬升，杜绝死锁与环形涡旋 */
        if (chosenSign != 0) {
          const int targetCell = (chosenSign > 0) ? lCell : rCell;
          const float targetCost = F.cost[targetCell];
          const float maxTol = (curClear >= 3) ? 0.25f : 0.12f;
          if (targetCost <= curCost + maxTol) {
            const float steerX = (chosenSign > 0) ? lx : rx;
            const float steerY = (chosenSign > 0) ? ly : ry;
            const float steerWeight = std::min(0.65f, 0.25f + (fOcc - 1.2f) * 0.25f);
            dx = dx * (1.0f - steerWeight) + steerX * steerWeight;
            dy = dy * (1.0f - steerWeight) + steerY * steerWeight;
            const float ldet2 = dx * dx + dy * dy;
            if (ldet2 > 1e-8f) {
              const float invLdet = fast_inv_sqrt(ldet2);
              dx *= invLdet; dy *= invLdet;
            }
            a.detourSign = (int8_t)chosenSign;
            a.detourTimer = 8;
            didAvoid = true;
          }
        }
      }
    }
  } else {
    a.detourSign = 0;
    a.detourTimer = 0;
  }

  const float probeDist = std::max(0.24f, std::min(0.40f, a.speed * ft * 3.5f));
  if (curClear < 2 && isBlocked(a.x + dx * probeDist, a.y + dy * probeDist)) {
    a.detourSign = 0; a.detourTimer = 0; /* 遇墙即刻熔断绕流，杜绝贴墙刮蹭 */
    /* 广域切向避障（严格限制在正前与横向两侧，剔除钝角倒退，严禁逆流倒退） */
    static const float ROT_CA[6] = { 0.93937f,  0.93937f,  0.70711f,  0.70711f,  0.17365f,  0.17365f};
    static const float ROT_SA[6] = { 0.34290f, -0.34290f,  0.70711f, -0.70711f,  0.98481f, -0.98481f};
    bool found = false;
    for (int k = 0; k < 6; k++) {
      const float rx = dx * ROT_CA[k] - dy * ROT_SA[k];
      const float ry = dx * ROT_SA[k] + dy * ROT_CA[k];
      if (!isBlocked(a.x + rx * probeDist, a.y + ry * probeDist)) {
        dx = rx; dy = ry; found = true; didAvoid = true; break;
      }
    }
    if (!found) {
      /* 回退到 8 邻域代价最小开放邻居（允许局部微幅逃逸，消灭死角凹槽原地不动） */
      int best = -1; float bs = 1e8f;
      for (int k = 0; k < 8; k++) {
        const int nx = cx + NB[k][0], ny = cy + NB[k][1];
        if (!S.inb(nx, ny)) continue;
        const int v = S.id(nx, ny);
        if (S.blocked[v] || F.dist[v] >= IINF) continue;
        if (NB[k][0] && NB[k][1]) {
          if (S.blocked[cy * S.w + nx] || S.blocked[ny * S.w + cx]) continue;
        }
        if (F.cost[v] < bs) { bs = F.cost[v]; best = v; }
      }
      if (best >= 0) {
        dx = (float)(best % S.w) + 0.5f - a.x;
        dy = (float)(best / S.w) + 0.5f - a.y;
        float d = std::sqrt(dx * dx + dy * dy);
        if (d > 1e-4f) { dx /= d; dy /= d; didAvoid = true; }
      }
    }
  }

  /* 帧间方向连续指数平滑阻尼：彻底废除硬断崖门限，确保航向平滑过渡无振荡 */
  if (!didAvoid) {
    const float oldSpd2 = a.vx * a.vx + a.vy * a.vy;
    if (oldSpd2 > 2.25e-4f) {
      const float invSpd = fast_inv_sqrt(oldSpd2);
      const float odx = a.vx * invSpd, ody = a.vy * invSpd;
      // 连续动态平滑插值 (EMA 航向滤波，转向速率受限但连续平滑无突变)
      const float alpha = std::min(0.30f * ft, 0.60f);
      float blendX = odx * (1.0f - alpha) + dx * alpha;
      float blendY = ody * (1.0f - alpha) + dy * alpha;
      const float blen2 = blendX * blendX + blendY * blendY;
      if (blen2 > 1e-4f) {
        const float invB = fast_inv_sqrt(blen2);
        dx = blendX * invB;
        dy = blendY * invB;
      }
    }
  }

  /* 速度驱动的帧占用阻抗控制 (Temporal Frame-Budget Occupancy Control) */
  const float occVal = S.getOcc(cx + cy * S.w);
  const float occFactor = std::max(0.25f, 1.0f - std::min(0.75f, occVal * 0.10f));
  const float vTarget = a.speed * occFactor;

  /* 连续标量加速度限幅：杜绝突然加速或急停顿挫 */
  a.v += std::min(0.008f * ft, std::max(-0.016f * ft, vTarget - a.v));
  if (a.v < 0.f) a.v = 0.f;
  const float sp = a.v * ft;

  /* 连续滑动碰撞检测与开阔区快速通道 (Clearance >= 3 & 无局部大挤压) */
  const float skinMargin = 0.22f;
  float sx = dx * sp, sy = dy * sp;

  // 【CFL 运动学守卫：单帧最大物理位移严格限幅 <= 0.40 格，数学上彻底杜绝隧穿】
  const float sLen2 = sx * sx + sy * sy;
  if (sLen2 > 0.16f) { // 0.40 * 0.40
    const float invSLen = 0.40f * fast_inv_sqrt(sLen2);
    sx *= invSLen;
    sy *= invSLen;
  }
  float nx = a.x + sx, ny = a.y + sy;

  // A step of at most .40 plus a skin of .22 cannot reach beyond
  // the immediate 3x3 neighbourhood, even in a crowded bin. Keep the
  // legacy boundary case where the outside is treated as a wall.
  const uint8_t wMask=S.wallMask[curCellId];
  if (!wMask || (curClear>=3 && occVal<2.0f)) {
    a.x = std::max(0.6f, std::min(S.w - 0.6f, nx));
    a.y = std::max(0.6f, std::min(S.h - 0.6f, ny));
    return;
  }

  // 1. 严格针对目标位置的边界安全检查（若距离临近正交墙体不足 0.22 则提前正交分解）
  {
    const float fcx = (float)cx, fcy = (float)cy;
    if ((wMask & 1) && nx < fcx + skinMargin) { nx = a.x; sx = 0.f; }
    if ((wMask & 2) && nx > fcx + 1.0f - skinMargin) { nx = a.x; sx = 0.f; }
    if ((wMask & 4) && ny < fcy + skinMargin) { ny = a.y; sy = 0.f; }
    if ((wMask & 8) && ny > fcy + 1.0f - skinMargin) { ny = a.y; sy = 0.f; }
  }

  if (isBlocked(nx, ny)) {
    if (!isBlocked(nx, a.y)) {
      ny = a.y;
    } else if (!isBlocked(a.x, ny)) {
      nx = a.x;
    } else {
      /* 内凹拐角双轴卡死解脱：寻找最顺流低代价开放邻居滑移，消灭死锁 */
      int bestK = -1; float minC = 1e8f;
      for (int k = 0; k < 8; k++) {
        const int px = cx + NB[k][0], py = cy + NB[k][1];
        if (S.inb(px, py) && !S.blocked[S.id(px, py)]) {
          float c = F.cost[S.id(px, py)];
          if (c < minC) { minC = c; bestK = k; }
        }
      }
      if (bestK >= 0) {
        nx = a.x + NB[bestK][0] * 0.05f * ft;
        ny = a.y + NB[bestK][1] * 0.05f * ft;
      } else {
        nx = a.x; ny = a.y;
      }
    }
  }

  /* 墙面连续柔和防穿垫层（Soft Skin Buffer）：与全局解穿透 0.22 完全统一对齐！
     防止 fieldStep 推过头再被 resolveWall 拉回引发同帧死循环震荡 */
  const int gx = (int)nx, gy = (int)ny;
  const float fx = nx - (float)gx, fy = ny - (float)gy;
  const float MARGIN = 0.22f;
  if (gx > 0 && S.blocked[S.id(gx - 1, gy)] && fx < MARGIN) nx = (float)gx + MARGIN;
  if (gx + 1 < S.w && S.blocked[S.id(gx + 1, gy)] && fx > 1.0f - MARGIN) nx = (float)gx + 1.0f - MARGIN;
  if (gy > 0 && S.blocked[S.id(gx, gy - 1)] && fy < MARGIN) ny = (float)gy + MARGIN;
  if (gy + 1 < S.h && S.blocked[S.id(gx, gy + 1)] && fy > 1.0f - MARGIN) ny = (float)gy + 1.0f - MARGIN;

  a.x = std::max(0.6f, std::min(S.w - 0.6f, nx));
  a.y = std::max(0.6f, std::min(S.h - 0.6f, ny));
}

/* ① 走廊序保持闭式推进（多车道版）：成员按 prog 降序单趟扫，横向按 LANE_W 分车道，
   序保持钳制仅在同一车道内生效——宽廊不再被压成单列（单列曾使 91 长巨廊
   吞吐 = 0.55GAP/0.06spd ≈ 9tick/人，326 人排空需 ~2900tick，CSR 封顶）。
   车道分配贪心：优先原车道，他人车道尾 prog 显著更空（>2）才换道；车道中心
   横向 lerp 收敛，换道期间瞬时贴近可接受（骑手间本就不做分离）。
   反冻结四件套：
   A. 释放冷却 releaseT：冷却期内 membership sync 不得重吸收，打破释放-重吸收回环
   B. 骑手慢尺度停滞：slowEMA 净位移 <0.5 持续 450t → 强制释放（与自由区同口径）
   C. 近终点自动释放：cost<6 的骑手释放给场流收尾（flow 档已证 100% CSR）
   D. 前进方向 cost 单调下降校验：廊合并后尾段可能卷曲远离终点，当场释放 */
/* ① 走廊连续横向流线闭式推进（废除离散车道吸附）：
   成员按主轴 prog 降序单趟推进，横向保持个体自身浮点坐标（自然连续横向展开，
   杜绝强制吸附在特定车道中线上导致的「成行成块」与换道跳槽引起的「上下乱跳」）。
   横向流线跟驰：仅当与前车横向距离小于有效半宽时触发跟车减速；
   并排粒子完全互不阻挡、自由并发穿行，遭遇阻滞时自动柔和横向分流，充分利用走廊截面。
   反冻结与中途复用全域贯通：
   A. 走廊出口直接与相连下游走廊无缝平滑交接（连续动量继承，免解离冷却）
   B. 离开走廊时瞬时速度连续注入 (vx, vy)，双线性流场无缝接管
   C. 近终点阈值优化至 cost<5.0f，全域路径中途任意点均作为全新起点接入队列推进 */
/* 1D 纵向微流线桶排序（消除大走廊内 std::sort 对 CPU 缓存的破坏性冲击） */
static inline void sortRiders1DBucket(std::vector<RiderRef>& ms, float len, Sim::RiderScratch& work) {
  const int nBuckets = std::max(2, (int)(len * 2.0f) + 2);
  auto& bCount = work.counts;
  auto& bOffset = work.offsets;
  auto& temp = work.sorted;

  if ((int)bCount.size() < nBuckets) {
    bCount.resize(nBuckets);
    bOffset.resize(nBuckets);
  }
  std::fill_n(bCount.data(), nBuckets, 0);

  const int n = (int)ms.size();
  if ((int)temp.size() < n) temp.resize(n);

  for (int i = 0; i < n; i++) {
    int b = (int)(ms[i].prog * 2.0f);
    if (b < 0) b = 0; else if (b >= nBuckets) b = nBuckets - 1;
    bCount[b]++;
  }

  int off = 0;
  for (int b = nBuckets - 1; b >= 0; b--) {
    bOffset[b] = off;
    off += bCount[b];
  }

  for (int i = 0; i < n; i++) {
    int b = (int)(ms[i].prog * 2.0f);
    if (b < 0) b = 0; else if (b >= nBuckets) b = nBuckets - 1;
    temp[bOffset[b]++] = ms[i];
  }

  std::copy_n(temp.data(), n, ms.data());
}

// Keep a single team size across the step. Repeatedly shrinking the team
// for a cheap pass can destroy and recreate worker threads on Windows.
static inline int actorTeam(int count) {
  if (count < 8192) return 1;
  const int workers=omp_get_max_threads();
  return count/1024 >= workers ? workers : 1;
}

static void corridorClosedAdvance(Sim& S, Field& F, float ft){
  static const float LAT_CLEARANCE = 0.46f;     /* 横向流线重叠半宽：横向距离>=此值免跟驰，自由并排 */
  static const float BIN_W = 0.25f;             /* 横向微流线桶宽，用于 O(1) 前车查询 */
  static const int   MAX_BINS = 64;

  const int numCorrs = (int)F.corrs.size();
  const int fieldIdx = (int)(&F - S.fields);

  for (int ci : F.activeCorrs) {
    if (ci >= 0 && ci < numCorrs) {
      F.corrs[ci].members.clear();
    }
  }
  F.activeCorrs.clear();

  const int nAg = (int)S.order.size();
  // Small scenes use the same stable cell order as the parallel gather.
  // Avoid three OpenMP barriers and two full per-thread corridor tables.
  const int parts = actorTeam(nAg);
  if (parts == 1) {
    for (int i : S.order) {
      const auto& a = S.agents[i];
      if (a.corr < 0 || a.corr >= numCorrs || a.field != fieldIdx) continue;
      auto& c = F.corrs[a.corr];
      if (c.members.empty()) F.activeCorrs.push_back(a.corr);
      c.members.push_back({(int32_t)i, progOf(a,c)});
    }
    std::sort(F.activeCorrs.begin(), F.activeCorrs.end());
  } else {
    // Count and scatter by fixed logical ranges. The OpenMP runtime may
    // provide different physical team sizes to these two loops.
    auto& offsets = S.corridorOffsets;
    if ((int)offsets.size() < parts) offsets.resize(parts);
    for (int part=0; part<parts; ++part) offsets[part].assign(numCorrs,0);
    auto boundary = [&](int part) { return int((int64_t)nAg * part / parts); };
    #pragma omp parallel for schedule(static) num_threads(parts)
    for (int part=0; part<parts; ++part) {
      auto& counts = offsets[part];
      const int end = boundary(part+1);
      for (int oi=boundary(part); oi<end; ++oi) {
        const auto& a = S.agents[S.order[oi]];
        if (a.corr >= 0 && a.corr < numCorrs && a.field == fieldIdx) ++counts[a.corr];
      }
    }
    for (int c=0; c<numCorrs; ++c) {
      int sum=0;
      for (int part=0; part<parts; ++part) {
        int& slot=offsets[part][c];
        const int count=slot;
        slot=sum;
        sum+=count;
      }
      if (sum) {
        F.activeCorrs.push_back(c);
        F.corrs[c].members.resize(sum);
      }
    }
    #pragma omp parallel for schedule(static) num_threads(parts)
    for (int part=0; part<parts; ++part) {
      auto& positions = offsets[part];
      const int end = boundary(part+1);
      for (int oi=boundary(part); oi<end; ++oi) {
        const int i = S.order[oi];
        const auto& a = S.agents[i];
        if (a.corr < 0 || a.corr >= numCorrs || a.field != fieldIdx) continue;
        auto& c = F.corrs[a.corr];
        c.members[positions[a.corr]++] = {(int32_t)i, progOf(a,c)};
      }
    }
  }

  const int nActive = (int)F.activeCorrs.size();
  // The serial solver sees the new jam score for earlier corridors and
  // the previous score for later ones. Never read those scores while a
  // parallel neighbour might be writing them. Movement and the next score
  // depend only on members' scalar speeds, which finishExit does not change.
  const bool deferExits = parts > 1 && nActive >= 16;
  // Scratch is owned by the world and never destroyed by OpenMP TLS
  // callbacks. Each active worker uses a distinct slot until the barrier.
  const int scratchCount=deferExits ? parts : 1;
  if ((int)S.riderScratch.size() < scratchCount) S.riderScratch.resize(scratchCount);
  if (deferExits) {
    S.exitBatches.resize(nActive);
    int total = 0;
    for (int i = 0; i < nActive; ++i) {
      const auto& c = F.corrs[F.activeCorrs[i]];
      S.exitBatches[i] = {total, 0, c.jamScore};
      total += (int)c.members.size();
    }
    if ((int)S.exitRequests.size() < total) S.exitRequests.resize(total);
  }
  auto finishExit = [&](const Corridor& c, Agent& a, float np) {
    const int cell = S.id(S.clampC(a.x), S.clampR(a.y));
    const int bx = S.clampC(a.x), by = S.clampR(a.y);
    int join = -1; float bc = F.cost[cell];
    for (int k = 0; k < 4; k++) {
      const int ex = bx + NB[k][0], ey = by + NB[k][1];
      if (!S.inb(ex, ey)) continue;
      const int v = S.id(ex, ey), nc = F.cellCorr[v];
      if (nc >= 0 && nc != a.corr && F.cost[v] < bc - 0.15f) {
        // 正交跨轴走廊严禁提前隔空换乘，防止尚未走出窄巷就突发 90 度转向撞墙
        if (c.axis != F.corrs[nc].axis) continue;
        if (F.corrs[nc].jamScore < 0.40f) {
          bc = F.cost[v]; join = nc;
        }
      }
    }
    if (join >= 0) {
      a.corr = join; a.releaseT = -9999;     /* 同轴连续并入下一条走廊，免冷却停滞 */
      a.slowX = a.x; a.slowY = a.y; a.slowT = 0; /* 同步重置慢尺度历史坐标 */
    } else if (np >= c.len - 0.22f) {
      /* 已经到达走廊物理尽头边界，果断释放回到自由流场，绝不滞留 */
      a.corr = -1; a.releaseT = S.tick;
      a.stuckT = a.slowT = 0;
      a.emaX = a.x; a.emaY = a.y;
      a.slowX = a.x; a.slowY = a.y;
      /* 离开走廊时赋予前向动量初速度，避免速度突降（支持斜向全向） */
      a.vx = c.dx * a.v;
      a.vy = c.dy * a.v;
    }
  };
  auto advanceCorridor = [&](int batchIdx) {
    int ci = F.activeCorrs[batchIdx];
    auto& c = F.corrs[ci];
    if (c.dead || c.members.empty()) return;
    auto& ms = c.members;

    if (ms.size() > 1 && ms.size() <= 64) {
      std::sort(ms.begin(), ms.end(), [](const RiderRef& a, const RiderRef& b){
        return a.prog > b.prog; });   /* 队首在前（保序） */
    } else if (ms.size() > 64) {
      sortRiders1DBucket(ms, c.len, S.riderScratch[deferExits ? omp_get_thread_num() : 0]);
    }

    float latLo = 0.f, latHi = 0.f;
    if (c.axis == 0) {
      latLo = (float)c.y0 + 0.22f; latHi = (float)c.y1 + 0.78f;
    } else if (c.axis == 1) {
      latLo = (float)c.x0 + 0.22f; latHi = (float)c.x1 + 0.78f;
    } else {
      latLo = -0.38f; latHi = 0.38f;
    }
    const int nBins = std::min(MAX_BINS, std::max(1, (int)((latHi - latLo) / BIN_W) + 1));

    float binProg[MAX_BINS];
    float binLat[MAX_BINS];
    std::fill_n(binProg, nBins, -1e9f);
    std::fill_n(binLat, nBins, -1e9f);

    const bool isSingleLane = (c.w <= 1);
    const float latCenter = (latLo + latHi) * 0.5f;
    float lastNp = 1e9f;

    // 走廊终点释放阈值与截面安全裕量 (走廊主轴尽头距墙至少留出 0.22 缓冲)
    const float corrMaxProg = (float)c.len - 0.22f;

    for (const auto& r : ms) {
      const int idx = r.idx;
      auto& a = S.agents[idx];
      const float p = r.prog;

      /* 走廊尽头自然释放：如果已经到达或越过走廊尽头，立即退出走廊交由自由流场接管 */
      if (p >= corrMaxProg - 0.05f) {
        a.corr = -1; a.releaseT = S.tick;
        a.stuckT = a.slowT = 0;
        a.emaX = a.x; a.emaY = a.y;
        a.slowX = a.x; a.slowY = a.y;
        if (c.axis == 0) { a.vx = (c.dir > 0 ? a.v : -a.v); a.vy = 0.f; }
        else if (c.axis == 1) { a.vx = 0.f; a.vy = (c.dir > 0 ? a.v : -a.v); }
        else { a.vx = c.dx * a.v; a.vy = c.dy * a.v; }
        continue;
      }

      /* 近终点释放（cost < 5.0 时交由场流平滑入终点） */
      const int cell0 = S.id(S.clampC(a.x), S.clampR(a.y));
      if (F.cost[cell0] < 5.0f) {
        a.corr = -1; a.releaseT = S.tick;
        a.stuckT = a.slowT = 0;
        a.emaX = a.x; a.emaY = a.y;
        a.slowX = a.x; a.slowY = a.y;
        continue;
      }

      /* 连续横向位置保持与微观步态蜿蜒（打破死板机械直线，形成自然流线） */
      float lat = 0.f;
      if (c.axis == 0) lat = a.y;
      else if (c.axis == 1) lat = a.x;
      else lat = (a.x - c.sx) * c.nx + (a.y - c.sy) * c.ny;

      const float curLatLo = isSingleLane ? (latCenter - 0.15f) : latLo;
      const float curLatHi = isSingleLane ? (latCenter + 0.15f) : latHi;
      lat = std::max(curLatLo, std::min(curLatHi, lat));
      const int myBin = std::max(0, std::min(nBins - 1, (int)((lat - latLo) / BIN_W)));

      /* 走廊横向流体展开势能：如果截面密集，向走廊两侧空旷微桶自然流散 */
      if (nBins > 2) {
        const int lCount = (myBin > 0) ? (binProg[myBin - 1] > -1e8f ? 1 : 0) : 2;
        const int rCount = (myBin + 1 < nBins) ? (binProg[myBin + 1] > -1e8f ? 1 : 0) : 2;
        if (lCount < rCount) {
          const float nLat = lat - 0.008f * ft;
          if (nLat >= curLatLo) lat = nLat;
        } else if (rCount < lCount) {
          const float nLat = lat + 0.008f * ft;
          if (nLat <= curLatHi) lat = nLat;
        }
      }

      /* 前车跟驰探测 */
      float minFrontProg = 1e9f;
      float frontLat = lat;
      bool hasFront = false;

      if (isSingleLane) {
        if (lastNp < 1e8f) {
          minFrontProg = lastNp;
          frontLat = latCenter;
          hasFront = true;
        }
      } else {
        /* 检查邻近横向微桶中处于流线重叠范围内的前车 */
        const int checkRadius = (int)(LAT_CLEARANCE / BIN_W) + 1;
        const int b0 = std::max(0, myBin - checkRadius);
        const int b1 = std::min(nBins - 1, myBin + checkRadius);

        for (int b = b0; b <= b1; b++) {
          if (binProg[b] > -1e8f && binProg[b] >= p) {
            const float dLat = std::fabs(lat - binLat[b]);
            if (dLat < LAT_CLEARANCE) {
              if (binProg[b] < minFrontProg) {
                minFrontProg = binProg[b];
                frontLat = binLat[b];
                hasFront = true;
              }
            }
          }
        }
      }

      /* 跟驰控制与柔性蠕行 */
      float vAllow = a.speed;
      if (hasFront) {
        const float gap = minFrontProg - p;
        if (gap > 0.52f) {
          vAllow = std::min(a.speed, (gap - 0.44f) * 0.90f);
        } else if (gap > 0.44f) {
          vAllow = std::max(0.015f, a.speed * 0.35f); /* 最小蠕行流速，打破长队假死 */
        } else {
          vAllow = 0.f;
        }

        if (!isSingleLane) {
          /* 连续横向柔和分流：仅在多车道内逼近前车时平滑向空侧绕流，静态哈希防左右横跳 */
          const float dLat = lat - frontLat;
          const float driftDir = (std::fabs(dLat) >= 0.05f) ? (dLat > 0.f ? 1.0f : -1.0f) : (((uint32_t)idx * 2654435761u) & 1 ? 1.0f : -1.0f);
          const float urgency = std::max(0.0f, 1.0f - gap / 1.5f);
          const float nLat = lat + driftDir * (0.005f + urgency * 0.010f) * ft;
          if (nLat >= latLo && nLat <= latHi) lat = nLat;
        }
      }

      /* 横向软边界柔和回弹（平滑阻尼限幅，绝无单帧大幅跳动） */
      if (lat < latLo) {
        const float shift = std::min(0.020f * ft, (latLo - lat) * 0.20f);
        lat += shift;
      } else if (lat > latHi) {
        const float shift = std::min(0.020f * ft, (lat - latHi) * 0.20f);
        lat -= shift;
      }

      /* 连续标量速度更新（平滑加速度限幅，消除突然加速急停） */
      const float maxAccel = 0.008f * ft;
      const float maxDecel = 0.016f * ft;
      a.v += std::min(maxAccel, std::max(-maxDecel, vAllow - a.v));
      if (a.v < 0.f) a.v = 0.f;

      float np = p + a.v * ft;
      if (np > corrMaxProg) np = corrMaxProg;
      if (hasFront) {
        float reqGap = 0.44f;
        if (!isSingleLane) {
          const float curDLat = std::fabs(lat - frontLat);
          if (curDLat < 0.44f) {
            reqGap = std::sqrt(0.44f * 0.44f - curDLat * curDLat);
          } else {
            reqGap = 0.f;
          }
        }
        /* 严格欧氏防重叠刚性截断：单车道 0.44 净距，多车道按斜向几何保距 */
        if (reqGap > 0.f && np > minFrontProg - reqGap) {
          np = minFrontProg - reqGap;
          if (np < p) np = p; /* 彻底禁止序保持将个体反向拉退！ */
          if (np < 0.f) {
            /* 入口排队饱和：无法容纳更多车辆，退出走廊由自由流场排队，严禁强行拍平在 0 导致重叠！ */
            a.corr = -1; a.releaseT = S.tick; a.advTick = S.tick;
            continue;
          }
          a.v = (np - p) / std::max(1e-4f, ft);
          if (a.v < 0.f) a.v = 0.f;
        }
      }

      float nx = a.x, ny = a.y;
      if (c.axis == 0) {
        nx = c.dir > 0 ? (float)c.x0 + np : (float)c.x1 + 1.0f - np;
        ny = lat;
      } else if (c.axis == 1) {
        ny = c.dir > 0 ? (float)c.y0 + np : (float)c.y1 + 1.0f - np;
        nx = lat;
      } else {
        /* 斜向走廊坐标反解：沿主轴单位向量前进 np，沿法向微调 lat */
        nx = c.sx + np * c.dx + lat * c.nx;
        ny = c.sy + np * c.dy + lat * c.ny;
      }

      /* 前进方向 cost 单调性校验 */
      {
        const int tv = S.id(S.clampC(nx), S.clampR(ny));
        if (F.cost[tv] > F.cost[cell0] + 0.5f) {
          a.corr = -1; a.releaseT = S.tick; a.advTick = S.tick; continue;
        }
      }

      /* 墙体阻隔与贴墙贴边安全校验：若推进候选点撞墙或侵入障碍物，立即解离走廊 */
      const int targetCell = S.id(S.clampC(nx), S.clampR(ny));
      if (S.blocked[targetCell]) {
        a.corr = -1; a.releaseT = S.tick; a.advTick = S.tick; continue;
      }
      if (!S.wallMask.empty()) {
        const uint8_t tm = S.wallMask[targetCell];
        const float tfx = nx - (float)S.clampC(nx), tfy = ny - (float)S.clampR(ny);
        if (((tm & 1) && tfx < 0.20f) || ((tm & 2) && tfx > 0.80f) ||
            ((tm & 4) && tfy < 0.20f) || ((tm & 8) && tfy > 0.80f)) {
          a.corr = -1; a.releaseT = S.tick; a.advTick = S.tick; continue;
        }
      }

      a.prx = a.x; a.pry = a.y;
      a.travel += std::fabs(nx - a.x) + std::fabs(ny - a.y);
      a.x = nx; a.y = ny;
      a.advTick = S.tick;                             /* 标记本 tick 推进已完成 */

      // 实时同步速度矢量，避免滞留零速
      if (c.axis == 0) { a.vx = (c.dir > 0 ? a.v : -a.v); a.vy = 0.f; }
      else if (c.axis == 1) { a.vx = 0.f; a.vy = (c.dir > 0 ? a.v : -a.v); }
      else { a.vx = c.dx * a.v; a.vy = c.dy * a.v; }

      /* 更新前车位置信息 */
      if (isSingleLane) {
        lastNp = np;
      } else {
        const int finalBin = std::max(0, std::min(nBins - 1, (int)((lat - latLo) / BIN_W)));
        binProg[finalBin] = np;
        binLat[finalBin] = lat;
      }

      /* 慢尺度停滞感知：停滞 25 帧（约 0.4 秒）主动解离脱离走廊，退回自由流场绕行，绝不原地卡死排队 */
      a.slowX += (a.x - a.slowX) * 0.05f; a.slowY += (a.y - a.slowY) * 0.05f;
      if (std::fabs(a.x - a.slowX) + std::fabs(a.y - a.slowY) >= 0.15f) a.slowT = 0; else a.slowT++;
      if (a.slowT > 25) {
        a.corr = -1; a.releaseT = S.tick; a.slowT = 0; a.advTick = S.tick;
        if (!isSingleLane) {
          const float sign = ((idx & 1) ? 1.0f : -1.0f);
          const int testX = S.clampC(a.x + c.nx * sign * 0.6f);
          const int testY = S.clampR(a.y + c.ny * sign * 0.6f);
          if (!S.blocked[S.id(testX, testY)]) {
            a.vx = c.nx * sign * 0.03f;
            a.vy = c.ny * sign * 0.03f;
          }
        }
        continue;
      }

      /* 出口区平滑衔接：到达尾部时，优先探测接续走廊直接连通 */
      if (np >= c.len - 1.2f) {
        if (deferExits) {
          auto& batch = S.exitBatches[batchIdx];
          S.exitRequests[batch.first + batch.count++] = {idx, np};
        } else finishExit(c, a, np);
      }
    }

    /* 先锋队首敏锐感知 + 走廊全域回溢评分 (Vanguard-Assisted Jam Score) */
    float slowCount = 0;
    const int numMembers = (int)ms.size();
    const int vanguardK = std::min(3, numMembers);
    float vanguardSlow = 0;
    for (int i = 0; i < numMembers; i++) {
      if (S.agents[ms[i].idx].v < 0.015f) {
        slowCount += 1.0f;
        if (i < vanguardK) vanguardSlow += 1.0f;
      }
    }
    const float avgJam = numMembers > 0 ? (slowCount / (float)numMembers) : 0.f;
    const float vanguardJam = vanguardK > 0 ? (vanguardSlow / (float)vanguardK) : 0.f;
    const float newJam = std::max(avgJam, vanguardJam * 0.85f);
    if (deferExits) S.exitBatches[batchIdx].newJam = newJam;
    else c.jamScore = newJam;
  };
  if (!deferExits) {
    for (int idx = 0; idx < nActive; idx++) advanceCorridor(idx);
  } else {
    #pragma omp parallel for schedule(dynamic, 8) num_threads(parts)
    for (int idx = 0; idx < nActive; idx++) {
#ifdef CFX_AUDIT_TEAMS
      // Observe the actual team in the tested loop, including runtime limits.
      if (idx == 0) S.observedCorridorTeam = omp_get_num_threads();
#endif
      advanceCorridor(idx);
    }
    // Publish exits and scores in precisely the serial corridor order.
    for (int i = 0; i < nActive; ++i) {
      const auto& batch = S.exitBatches[i];
      auto& c = F.corrs[F.activeCorrs[i]];
      for (int j = 0; j < batch.count; ++j) {
        const auto& request = S.exitRequests[batch.first + j];
        finishExit(c, S.agents[request.idx], request.prog);
      }
      c.jamScore = batch.newJam;
    }
  }
}

// Per-worker scratch shared by consecutive actors in one bin. Up to 32
// candidates are enough for most crowded cells. If the prefix doesn't
// contain all 16 accepted neighbours, fall back to the complete scalar walk.
struct alignas(32) SeparationBatch {
#ifdef CFX_BATCHED_SEPARATION
  float x[32]{}, y[32]{}, d2[32];
  uint32_t group[32]{};
  int index[32];
  int cell=-1, count=0;
  bool truncated=false;
  uint32_t hard, soft, cohesive;

  void gather(const Sim& s, int v, unsigned occupied, const int* offsets) {
    cell=v;
    count=0;
    truncated=false;
    while (occupied) {
      const int k=__builtin_ctz(occupied);
      occupied&=occupied-1;
      const auto& bin=s.grid[v+offsets[k]];
      const int end=bin.start+bin.count;
      for (int j=bin.start;j<end;++j) {
        const auto& o=s.hotAgents[j];
        index[count]=j;
        x[count]=o.x;
        y[count]=o.y;
        group[count]=o.group;
        if (++count==32) {
          truncated=occupied || j+1<end;
          return;
        }
      }
    }
  }

  bool classify(const HotAgent& a, int self, uint32_t skipGroup, float hardD2) {
    // The center bin is always first. The tail of the final vector is
    // initialized, but its unused lanes must never enter the contact cap.
    if (!count) return false;
    uint32_t valid=UINT32_MAX>>(32-count);
    if (unsigned(self)<32u) valid&=~(1u<<self);
    uint32_t nearby=0;
    hard=soft=cohesive=0;
    for (int i=0;i<count;i+=8) {
      const auto dx=_mm256_set1_ps(a.x)-_mm256_load_ps(x+i);
      const auto dy=_mm256_set1_ps(a.y)-_mm256_load_ps(y+i);
      const auto distance=dx*dx+dy*dy;
      _mm256_store_ps(d2+i,distance);
      const auto groups=_mm256_load_si256(reinterpret_cast<const __m256i*>(group+i));
      const auto skip=_mm256_cmpeq_epi32(groups,_mm256_set1_epi32(int(skipGroup)));
      valid&=~(uint32_t(_mm256_movemask_ps(_mm256_castsi256_ps(skip)))<<i);
      auto closer=[&](float limit) {
        auto bits=_mm256_cmp_ps(distance,_mm256_set1_ps(limit),_CMP_LT_OQ);
        return uint32_t(_mm256_movemask_ps(bits))<<i;
      };
      nearby|=closer(1.44f);
      hard|=closer(hardD2);
      soft|=closer(.64f);
      cohesive|=closer(1.f);
    }
    nearby&=valid;
    if (truncated && __builtin_popcount(nearby)<16) return false;
    // Deposit low bits into occupied lanes in canonical visit order.
    const uint32_t first16=_pdep_u32(0xffffu,nearby);
    cohesive&=_pdep_u32(63u,nearby);
    hard&=first16;
    soft=((soft&first16)|cohesive)&~hard;
    return true;
  }
#endif
};

template<class Finish> static void separate(Sim& S, float ft, const Finish& finish){
  const int n = (int)S.order.size();
  static const float HARD_D = 0.44f;
  static const float HARD_D2 = HARD_D * HARD_D;

  // All actors in a bin visit the same occupied neighbours in the same
  // order. Compute their mask once, before any collision corrections.
  const int W=S.w;
  const int offsets[9]={0,1,-1,W,-W,W+1,-W+1,W-1,-W-1};
  static constexpr int dx[9]={0,1,-1,0,0,1,1,-1,-1};
  static constexpr int dy[9]={0,0,0,1,-1,1,-1,1,-1};
  const bool packed=S.V>=65536;
  if (packed) {
    auto& words=S.occupiedWords;
    // One padded read word lets a horizontal 3-bit window straddle words.
    words.resize((size_t(S.V)+31)/32+1,0);
    for (int v:S.activeCells) words[v>>5]|=uint32_t(1)<<(v&31);
  }
  static constexpr auto permute=[] {
    // Left-to-right triples: center row, lower row, upper row. Preserve
    // the canonical agent visitation order even under the 16-neighbour cap.
    std::array<unsigned short,512> order{};
    constexpr int bit[]={1,2,0,4,7,5,8,3,6};
    for (int mask=0;mask<512;++mask)
      for (int j=0;j<9;++j)
        order[mask]|=((mask>>bit[j])&1)<<j;
    return order;
  }();
  auto markCell=[&](int v) {
    int mask=1;
    const int x=v%W;
    if (x && x+1<W && v>=W && v+W<S.V) {
      if (packed) {
        auto window=[&](int i) {
          const int start=i-1;
          uint64_t pair;
          std::memcpy(&pair,&S.occupiedWords[start>>5],sizeof(pair));
          return unsigned((pair>>(start&31))&7);
        };
        mask=permute[window(v)|(window(v+W)<<3)|(window(v-W)<<6)];
      } else {
        for (int k=1;k<9;++k) mask|=int(S.grid[v+offsets[k]].count!=0)<<k;
      }
    } else {
      const int y=v/W;
      for (int k=1;k<9;++k)
        if (S.inb(x+dx[k],y+dy[k]) && S.grid[v+offsets[k]].count) mask|=1<<k;
    }
    S.grid[v].cur=mask;
  };
  for (int v:S.activeCells) markCell(v);
  if (packed) for (int v:S.activeCells) S.occupiedWords[v>>5]=0;
  auto separateAgent = [&](int oi, [[maybe_unused]] SeparationBatch& batch) {
    const int id=S.order[oi];
    auto& a=S.agents[id];
    if (a.dead) return;
    const int ax=(int)a.x, ay=(int)a.y;
    const int cCenter=S.agentCell[id];
    unsigned occupied=unsigned(S.grid[cCenter].cur);
    if (occupied==1 && S.grid[cCenter].count==1) {
      const float fx=a.x-ax, fy=a.y-ay;
      if ((fx>=.20f && fx<=.80f && fy>=.20f && fy<=.80f) || (!a.ix && !a.iy)) return;
    }
    const uint32_t skipGroup=S.flagCorr && S.flagClosedQ && a.corr>=0 ?
                             S.hotAgents[oi].group : UINT32_MAX;
    const uint32_t field=uint32_t(a.field);
    float ix=a.ix,iy=a.iy,speed=a.v;
    int checked = 0;
    int numContacts = 0;
    float hx = 0.f, hy = 0.f;

    /* 外提 a 的朝向不变量：直接复用 hotAgents 预归一化单位向量，0开方0除法 */
    const float hx_a = S.hotAgents[oi].dirX;
    const float hy_a = S.hotAgents[oi].dirY;
    // Build the lateral basis once. The bins already reflect post-movement positions.
    float rightX = 0.f, rightY = 0.f;
    const float fdx0 = S.fields[a.field].dirX[cCenter];
    const float fdy0 = S.fields[a.field].dirY[cCenter];
    const float flen2 = fdx0*fdx0 + fdy0*fdy0;
    if (flen2 > 1e-4f) {
      const float invF = fast_inv_sqrt(flen2);
      rightX = -fdy0 * invF; rightY = fdx0 * invF;
    } else if (hx_a != 0.f || hy_a != 0.f) {
      rightX = -hy_a; rightY = hx_a;
    }

    auto hardContact=[&](const HotAgent& o, float ddx, float ddy, float d2) {
      /* 1. 硬核接触：d2 < 0.1936f (d < 0.44f) */
      numContacts++;
      if (d2 < 0.0025f) {
        /* 幽灵死锁与超微距 (d < 0.05) */
        float dirX, dirY;
        if (d2 > 1e-6f) {
          const float invD = fast_inv_sqrt(d2);
          dirX = ddx * invD; dirY = ddy * invD;
        } else {
          struct Axis {float x,y;};
          static const auto axes=[] {
            std::array<Axis,628> table{};
            for (int i=0;i<628;++i) {
              float rad=float(i)*.01f;
              table[i]={std::cos(rad),std::sin(rad)};
            }
            return table;
          }();
          const auto& axis=axes[(uint64_t(a.spawnTick)*73 + uint64_t(o.agentIdx)*37 + uint64_t(S.tick)*11)%628];
          dirX=axis.x; dirY=axis.y;
        }
        hx += dirX * 0.06f;
        hy += dirY * 0.06f;
      } else {
        /* 代数化简：(HARD_D - d) * 0.5f * (ddx / d) = ddx * (HARD_D * invD - 1.0f) * 0.5f
           【Tait 饱和有界流体状态方程】：对重叠深度引入双曲渐近饱和约束，彻底消除千人高密堆积挤压下的弹力爆炸发散 */
        const float invD = fast_inv_sqrt(d2);
        float penetration = HARD_D * invD - 1.0f;
        if (penetration > 0.60f) {
          const float x=(penetration-.60f)*2.f;
          // For x>=10 the correctly rounded binary32 value is 1.
          penetration=.60f+.15f*(x>=10.f ? 1.f : std::tanh(x));
        }
        const float scale = penetration * 0.50f;
        hx += ddx * scale;
        hy += ddy * scale;
      }
    };
    auto softContact=[&](const HotAgent& o, float ddx, float ddy, float d2, bool cohere) {
      /* 2. 跨走廊、跨阵营或自由区：纯乘加点积，零开方零除法 */
      const float dot = hx_a * o.dirX + hy_a * o.dirY;

      if (dot > 0.55f && field == o.group % MAX_FIELDS) {
        /* A. 同向同阵营意图群组：致密紧凑锁合，消除虚空膨胀气垫 */
        if (d2 < 0.2304f) { // d < 0.48f (仅略大于刚体直径 0.44f，将团块紧密内聚在一起)
          const float invD = fast_inv_sqrt(d2);
          const float d = d2 * invD;
          const float f = (0.48f - d) * 0.10f;
          ix += (ddx * invD) * f; iy += (ddy * invD) * f;
        } else if (cohere) {
          const float toNeighLat = (-ddx) * rightX + (-ddy) * rightY;
          const float cohF = toNeighLat * 0.035f * ft;
          ix += rightX * cohF;
          iy += rightY * cohF;
        }
      } else if (dot < -0.20f || field != o.group % MAX_FIELDS) {
        /* B. 对向冲突群组或跨阵营交汇：感知距离适度收敛至 0.80f (避免超前大距离炸散) */
        if (d2 < 0.64f) { // d < 0.80f
          const float invD = fast_inv_sqrt(d2);
          const float d = d2 * invD;
          const float force = (0.80f - d) * 0.12f;
          const int testRight = S.id(S.clampC(a.x + rightX * 0.5f), S.clampR(a.y + rightY * 0.5f));
          if (!S.blocked[testRight]) {
            ix += rightX * force;
            iy += rightY * force;
          } else {
            speed *= 0.88f;
          }
        }
      } else {
        /* C. 交叉垂直群组：纯运动学减速让行，零开方 */
        if (d2 < 0.64f) {
          const bool myTurn = ((id + (S.tick >> 2)) & 1) == 0;
          if (!myTurn) {
            speed *= 0.65f;
          }
        }
      }
    };

#ifdef CFX_BATCHED_SEPARATION
    const auto& center=S.grid[cCenter];
    if (center.count>=2) {
      if (batch.cell!=cCenter) batch.gather(S,cCenter,occupied,offsets);
      if (batch.classify(S.hotAgents[oi],oi-center.start,skipGroup,HARD_D2)) {
        // Hard contacts only accumulate positional correction. Soft contacts
        // update impulse and speed. Preserve summation order within each.
        for (auto bits=batch.hard;bits;bits&=bits-1) {
          const int j=__builtin_ctz(bits);
          const auto& o=S.hotAgents[batch.index[j]];
          hardContact(o,a.x-o.x,a.y-o.y,batch.d2[j]);
        }
        for (auto bits=batch.soft;bits;bits&=bits-1) {
          const int j=__builtin_ctz(bits);
          const auto& o=S.hotAgents[batch.index[j]];
          softContact(o,a.x-o.x,a.y-o.y,batch.d2[j],(batch.cohesive>>j)&1u);
        }
        occupied=0;
      }
    }
#endif

    static const int MAX_CHECK = 16;
    while (occupied && checked<MAX_CHECK) {
      const int k=__builtin_ctz(occupied);
      occupied &= occupied-1;
      const auto& bin=S.grid[cCenter+offsets[k]];
      const int s0 = bin.start, s1 = s0 + bin.count;
      for (int si = s0; si < s1 && checked < MAX_CHECK; si++) {
        const auto& o = S.hotAgents[si];

        // 走廊内部流管彻底豁免 2D 两两碰撞：与 closedRider 三重门对齐（corr+closedq 全开才豁免）。
        // classic（closedq=0）骑手靠 fieldStep 行进必须保留排斥；mid-run 翻 flow（corr=0）后残留 corr
        // 的旧骑手已无队列纪律，同样不得豁免；跨场同编号走廊是不同实体，亦不豁免
        if ((o.group == skipGroup) | (si == oi)) continue;

        const float ddx = a.x - o.x;
        const float ddy = a.y - o.y;
        const float d2 = ddx * ddx + ddy * ddy;
        // Keep counting the entire 1.2-radius neighbourhood for the cap,
        // but only branch once on whether any force can act on this pair.
        const bool cohere=checked<6;
        checked+=int(d2<1.44f);
        if (d2 >= (cohere ? 1.f : .64f)) continue;

        if (d2 < HARD_D2) {
          hardContact(o,ddx,ddy,d2);
        } else {
          softContact(o,ddx,ddy,d2,cohere);
        }
      }
    }

    /* 硬核接触刚性解穿透：若触发接触则确保流场基底已完成解析供防后退投影使用 */
    if (numContacts > 0) {
      float hLen2 = hx*hx + hy*hy;
      // 若受两方或多方对称挤压（一左一右 1D Jamming 或高静水压死锁，模长极小），注入微弱连续法向微扰（禁止随帧振荡）
      if (numContacts >= 2 && hLen2 < 0.0010f) {
        const float reliefMag = 0.015f;
        const float sign = (((uint32_t)id * 2654435761u) & 1) ? 1.0f : -1.0f;
        if (rightX != 0.f || rightY != 0.f) {
          hx += rightX * sign * reliefMag;
          hy += rightY * sign * reliefMag;
        } else {
          hx += sign * reliefMag;
        }
        hLen2 = hx*hx + hy*hy;
      }
      const float MAX_PROJ = 0.16f; // 单帧硬核位置修正上限（约航速2倍），保证刚性且绝不超调穿墙
      if (hLen2 > MAX_PROJ * MAX_PROJ) {
        const float invH = MAX_PROJ * fast_inv_sqrt(hLen2);
        hx *= invH; hy *= invH;
      }

      /* 【裁决 1 & 4】：接触力学防后退正交投影 (Anti-Retreat Orthogonal Projection)
         严禁硬核排斥将实体向后倒推。向后分量被截断归零并 100% 转移至侧向正交展开轴，
         并施加运动学刹车制动消解侵入源，保证几何刚性解穿透的同时彻底杜绝向后倒退！ */
      if (flen2 > 1e-4f) {
        const float fwd = hx * fdx0 + hy * fdy0;
        const float lat = hx * rightX + hy * rightY;
        if (fwd < 0.f) {
          const float signR = (lat != 0.f) ? (lat > 0.f ? 1.0f : -1.0f) : ((((uint32_t)id * 2654435761u) & 1) ? 1.0f : -1.0f);
          // 仅保留 20% 的侧向微幅展开，80% 依靠自然刹车吸收，消除中心向外侧的超压横向离心喷射
          const float newLat = lat + signR * (-fwd) * 0.20f;
          hx = newLat * rightX;
          hy = newLat * rightY;
          speed = std::max(0.f, speed + fwd * 0.5f); // 纵向受阻转为运动学自然制动
        }
      }
    }

    /* 分离冲量饱和模长截断：限制避障总推力不得超过单步步长的 60% */
    const float iLen2 = ix*ix + iy*iy;
    const float MAX_IMP = a.speed * ft * 0.60f;
    if (iLen2 > MAX_IMP * MAX_IMP) {
      const float invI = MAX_IMP * fast_inv_sqrt(iLen2);
      ix *= invI; iy *= invI;
    }

    /* 【裁决 1 & 4】：分离冲量防后退正交投影，消除隔帧倒拽 */
    const float iLen2Post = ix*ix + iy*iy;
    if (iLen2Post > 1e-6f) {
      if (flen2 > 1e-4f) {
        const float fwdI = ix * fdx0 + iy * fdy0;
        const float latI = ix * rightX + iy * rightY;
        if (fwdI < 0.f) {
          const float signR = (latI != 0.f) ? (latI > 0.f ? 1.0f : -1.0f) : ((((uint32_t)id * 2654435761u) & 1) ? 1.0f : -1.0f);
          const float newLatI = latI + signR * (-fwdI) * 0.20f;
          ix = newLatI * rightX;
          iy = newLatI * rightY;
        }
      }
    }

    a.ix=ix; a.iy=iy; a.v=speed;

    /* 释放硬核解穿透投影并进行连续贴墙滑动检测 */
    if (std::fabs(hx) > 1e-4f || std::fabs(hy) > 1e-4f) {
      float nx = a.x + hx, ny = a.y + hy;
      auto isBlocked = [&](float cx, float cy) {
        int gx = S.clampC(cx), gy = S.clampR(cy);
        return S.blocked[S.id(gx, gy)];
      };
      if (isBlocked(nx, ny)) {
        if (!isBlocked(nx, a.y)) { ny = a.y; }
        else if (!isBlocked(a.x, ny)) { nx = a.x; }
        else {
          /* 沿顺流开放格做切向滑动，绝不冻结硬核排斥 */
          int bestK = -1; float minC = 1e8f;
          for (int k = 0; k < 8; k++) {
            const int px = ax + NB[k][0], py = ay + NB[k][1];
            if (S.inb(px, py) && !S.blocked[S.id(px, py)]) {
              float c = S.fields[a.field].cost[S.id(px, py)];
              if (c < minC) { minC = c; bestK = k; }
            }
          }
          if (bestK >= 0) {
            nx = a.x + NB[bestK][0] * 0.05f * ft;
            ny = a.y + NB[bestK][1] * 0.05f * ft;
          } else {
            nx = a.x; ny = a.y;
          }
        }
      }
      /* 墙面连续柔和防穿垫层（Soft Skin Buffer）：杜绝被同伴挤入墙体内 */
      const int gx = (int)nx, gy = (int)ny;
      const float fx = nx - (float)gx, fy = ny - (float)gy;
      const float MARGIN = 0.12f;
      if (gx > 0 && S.blocked[S.id(gx - 1, gy)] && fx < MARGIN) nx = (float)gx + MARGIN;
      if (gx + 1 < S.w && S.blocked[S.id(gx + 1, gy)] && fx > 1.0f - MARGIN) nx = (float)gx + 1.0f - MARGIN;
      if (gy > 0 && S.blocked[S.id(gx, gy - 1)] && fy < MARGIN) ny = (float)gy + MARGIN;
      if (gy + 1 < S.h && S.blocked[S.id(gx, gy + 1)] && fy > 1.0f - MARGIN) ny = (float)gy + 1.0f - MARGIN;

      a.x = std::max(0.6f, std::min(S.w - 0.6f, nx));
      a.y = std::max(0.6f, std::min(S.h - 0.6f, ny));
    }
  };
  // The cost of waking a sleeping team can exceed the entire small-world tick.
  if (actorTeam(n) == 1) {
    SeparationBatch batch;
    for (int oi = 0; oi < n; oi++) { separateAgent(oi,batch); finish(oi); }
  } else {
    #pragma omp parallel
    {
      SeparationBatch batch;
      #pragma omp for schedule(guided, 256)
      for (int oi = 0; oi < n; oi++) { separateAgent(oi,batch); finish(oi); }
    }
  }
}

/* 稀疏活跃单元格重建空间网格 (严格 O(N)，消灭全图 O(V) 内存清零与拷贝) */
static void rebuildGrid(Sim& S) {
  for (int cid : S.activeCells) {
    S.grid[cid].count = 0;
  }
  S.activeCells.clear();

  int nAlive = 0;
  const int nAg = (int)S.agents.size();
  if ((int)S.agentCell.size() < nAg) S.agentCell.resize(nAg);
  for (int i = 0; i < nAg; i++) {
    const auto& a = S.agents[i];
    if (!a.dead) {
      int cid = S.id(S.clampC(a.x), S.clampR(a.y));
      S.agentCell[i] = cid;
      if (S.grid[cid].count == 0) {
        S.activeCells.push_back(cid);
      }
      S.grid[cid].count++;
      nAlive++;
    } else {
      S.agentCell[i] = -1;
    }
  }
  int offset = 0;
  for (int cid : S.activeCells) {
    S.grid[cid].start = offset;
    S.grid[cid].cur = offset;
    offset += S.grid[cid].count;
  }
  S.order.resize(nAlive);
  for (int i = 0; i < nAg; i++) {
    const int cid = S.agentCell[i];
    if (cid < 0) continue;
    S.order[S.grid[cid].cur++] = i;
  }
  S.gridValid = true;
}

// A serialized OpenMP region still enters the runtime. Execute the same
// loop directly below the parallel threshold, including on single-core hosts.
template<class Body>
static inline void forEachAgent(int count, const Body& body) {
  if (actorTeam(count) == 1) {
    for (int oi=0; oi<count; ++oi) body(oi);
  } else {
    #pragma omp parallel for schedule(static, 512)
    for (int oi=0; oi<count; ++oi) body(oi);
  }
}

static void step(Sim& S, float dtMs){
  S.tick++;
  const float ft = std::min(2.5f, dtMs / 16.666f);
  if (S.nFields <= 0) return;

  /* 动态建造惰性增量更新：统一合并多笔刷事件，单趟重算净空与流场 */
  if (S.mapDirty) {
    recountOpen(S);
    for (int f = 0; f < S.nFields; f++) computeField(S, S.fields[f]);
    if (S.flagResolveWall) {
      #pragma omp parallel for schedule(static, 512) if(actorTeam((int)S.agents.size()) > 1)
      for (int i = 0; i < (int)S.agents.size(); i++) {
        auto& a = S.agents[i];
        if (!a.dead) resolveAgentWallCollision(S, a, 0.22f);
      }
    }
    S.mapDirty = false;
  }

  if (S.flagCorr && S.corrDirty && (S.tick - S.lastCorrRebuild >= 15)) {
    rebuildCorridors(S);
  }

  /* ④ 空间网格缓存与顺序复用：仅在网格失效或初次运行时构建 */
  if (!S.gridValid || S.order.empty()) {
    rebuildGrid(S);
  }
  const int alive = (int)S.order.size();

  /* 走廊成员资格同步（逐帧重评估承诺；冷却期内禁止重吸收，打破释放-重吸收回环） */
  if (S.flagCorr) {
    const int nAg = (int)S.order.size();
    auto syncAgent = [&](int oi) {
      const int i = S.order[oi];
      auto& a = S.agents[i];
      if (a.dead) return;
      Field& F = S.fields[a.field];
      const int cell = S.agentCell[i];
      const int cc = F.cellCorr[cell];
      if (cc == a.corr) return;
      if (S.flagClosedQ && cc >= 0 && F.cost[cell] < 5.0f) return; /* 近终点永不入廊，场流收尾 */

      /* 保护巡航中的走廊个体：禁止在交叉点被垂直/斜向走廊劫持 */
      if (a.corr >= 0 && cc >= 0) {
        const auto& curC = F.corrs[a.corr];
        const float curP = progOf(a, curC);
        if (curP >= 0.f && curP < curC.len - 0.22f) {
          return;
        }
      }

      if (S.flagClosedQ && a.corr < 0 && cc >= 0 && S.tick - a.releaseT < 15) return; /* 冷却（15t 充足阻尼防刚释放抖动） */
      if (S.flagClosedQ && a.corr < 0 && cc >= 0 && F.corrs[cc].jamScore > 0.40f) {
        /* 入口饱和回溢：若法向开阔则向外侧滑移让道；若法向是墙则严禁强推，交由自由流场排队 */
        auto& tc = F.corrs[cc];
        const float sign = ((int)(a.x * 7.f) ^ (int)(a.y * 11.f)) & 1 ? 1.0f : -1.0f;
        const int testX = S.clampC(a.x + tc.nx * sign * 0.8f);
        const int testY = S.clampR(a.y + tc.ny * sign * 0.8f);
        if (!S.blocked[S.id(testX, testY)]) {
          a.vx = tc.nx * sign * a.speed * 0.6f;
          a.vy = tc.ny * sign * a.speed * 0.6f;
          return;
        }
      }

      /* 检查入廊流动方向对齐度：放宽入廊夹角限制（只要有正向前进意图即可顺滑入廊） */
      if (a.corr < 0 && cc >= 0) {
        auto& tc = F.corrs[cc];
        const float fdx = F.dirX[cell], fdy = F.dirY[cell];
        if (fdx * tc.dx + fdy * tc.dy < 0.05f) return;
      }

      if (a.corr >= 0 && cc < 0) {
        a.releaseT = S.tick;
        a.stuckT = a.slowT = 0;
        a.emaX = a.x; a.emaY = a.y;
        a.slowX = a.x; a.slowY = a.y;
      } else if (a.corr < 0 && cc >= 0) {
        a.stuckT = a.slowT = 0;
        a.emaX = a.x; a.emaY = a.y;
        a.slowX = a.x; a.slowY = a.y;
        if (progOf(a, F.corrs[cc]) > 0.5f) {
          #pragma omp atomic /* 并行同步走廊成员时，各线程可同时进入此分支。 */
          S.midEntry++; /* 中途入廊=路径任意点作为新起点的复用兑现 */
        }
        const float oldSpd = std::hypot(a.vx, a.vy);
        a.v = std::min(a.speed, std::max(a.speed * 0.4f, oldSpd)); /* 继承自由区速度，平滑无感融入队列 */
        auto& tc = F.corrs[cc];
        a.vx = tc.dx * a.v; a.vy = tc.dy * a.v;                   /* 入廊瞬间平滑对齐至走廊主轴流向 */
      }
      a.corr = cc;                                                    /* 站上廊格自动入廊 */
    };
    forEachAgent(nAg, syncAgent);
    /* 闭队推进仅在走廊系统开启时才有意义：flow 纯流体模式（flagCorr=0）下走廊恒为空，
       此处若不短路，两趟并行收集的 fork-join 屏障开销会白付（小图上约 +15% 帧耗时） */
    if (S.flagCorr && S.flagClosedQ)
      for (int f = 0; f < S.nFields; f++) corridorClosedAdvance(S, S.fields[f], ft);
  }

  /* 逐个体更新（OpenMP 全核高并发流水线推进：Thread-Local 聚合消除热循环 Atomic 与 Critical 锁争用） */
  int localArrived = 0;
  double localTravel = 0.0, localOptimal = 0.0;
  int localMakespan = 0, localLost = 0;

  auto moveAgent = [&](int oi, int& localArrived, double& localTravel, double& localOptimal, int& localLost, int& localMakespan) {
    const int aIdx = S.order[oi];
    Agent& a = S.agents[aIdx];
    if (a.dead) return;
    Field& F = S.fields[a.field];
    const bool closedRider = S.flagCorr && S.flagClosedQ && a.corr >= 0;
    // 【关键时序修正】：走廊骑手的 prx/pry 已由走廊 advance 记账；仅非走廊自由个体在此更新 prx/pry
    if (!closedRider) { a.prx = a.x; a.pry = a.y; }
    const int cell = S.agentCell[aIdx];
    const int crowd = S.grid[cell].count;

    /* 到达判定：门区自适应排队吸收，消除通量颈缩与终点大饼堆叠 */
    bool atGoal=F.cost[cell]<=1.0f;
    if (!atGoal && F.cost[cell]<=3.8f) {
      const float gdx=a.x-(F.gx+0.5f),gdy=a.y-(F.gy+0.5f);
      const int goalCrowd=F.gx>=0 && F.gy>=0 ? S.grid[S.id(F.gx,F.gy)].count : 0;
      const float rad=1.20f+std::min(2.50f,float(goalCrowd)*0.08f);
      atGoal=gdx*gdx+gdy*gdy<rad*rad;
    }
    if (atGoal) {
      a.dead = true;
      localArrived++;
      localTravel += a.travel;
      localOptimal += a.optimal;
      const int t = S.tick - a.spawnTick;
      if (t > localMakespan) localMakespan = t;
      return;
    }

    if (closedRider) {
      // 走廊骑手在正常行进时不计受困；若受困超过 15 帧则解除走廊回归自由场流
      if (a.stuckT > 15) {
        a.corr = -1;
        a.releaseT = S.tick;
        a.stuckT = 0;
      }
    } else {
      const float curCost = F.cost[cell];

      /* 孤岛隔间/封死盲端安全回收：若不可达终点且停滞，予以安全离场避免悬挂散点 */
      if (F.dist[cell] >= IINF) {
        a.stuckT += 2;
        if (a.stuckT > 200) {
          a.dead = true;
          localLost++;
          return;
        }
      }

      /* 严格真实受困降权自解脱：帧末统一根据真实实际位移结算 stuckT */
      const bool stuckDeep = (a.stuckT > 60 && curCost >= 4.0f);
      if (a.stuckT > 600 && curCost >= 4.0f && crowd <= 2) {
        a.dead = true;
        localLost++;
        return;
      }
      fieldStep(S, F, a, ft, stuckDeep ? 0.25f : 1.f);                /* 受困降权退火 */
      /* 分离冲量平滑释放（连续滑动校验，避免被冲量推进阻挡格导致撤销顿挫） */
      if (std::fabs(a.ix) > 1e-4f || std::fabs(a.iy) > 1e-4f) {
        float nx = a.x + a.ix, ny = a.y + a.iy;
        auto isBlocked = [&](float cx, float cy) {
          int gx = S.clampC(cx), gy = S.clampR(cy);
          return S.blocked[S.id(gx, gy)];
        };
        if (isBlocked(nx, ny)) {
          if (!isBlocked(nx, a.y)) {
            ny = a.y;
          } else if (!isBlocked(a.x, ny)) {
            nx = a.x;
          } else {
            nx = a.x; ny = a.y;
          }
        }
        a.x = std::max(0.6f, std::min(S.w - 0.6f, nx));
        a.y = std::max(0.6f, std::min(S.h - 0.6f, ny));
        a.ix *= 0.45f; a.iy *= 0.45f;
      }
    }

    /* 墙压兜底（平时由连续滑动碰撞与 Soft Skin 保证，仅在初生或强外力穿模时生效） */
    if (S.blocked[S.id(S.clampC(a.x), S.clampR(a.y))]) {
      const int v = findOpen(S, F, S.clampC(a.x), S.clampR(a.y), 6);
      if (v >= 0) {
        a.x = (float)(v % S.w) + 0.5f;
        a.y = (float)(v / S.w) + 0.5f;
        a.vx = a.vy = 0.f;
      }
    }
  };
  if (actorTeam(alive) == 1) {
    for (int oi = 0; oi < alive; oi++) moveAgent(oi, localArrived, localTravel, localOptimal, localLost, localMakespan);
  } else {
    #pragma omp parallel for schedule(static, 512) reduction(+:localArrived, localTravel, localOptimal, localLost) reduction(max:localMakespan)
    for (int oi = 0; oi < alive; oi++) moveAgent(oi, localArrived, localTravel, localOptimal, localLost, localMakespan);
  }

  /* 循环结束单次无锁汇总：彻底消除热循环内多核 Cacheline 颠簸 */
  S.arrived += localArrived;
  S.travelSum += localTravel;
  S.optimalSum += localOptimal;
  S.lost += localLost;
  if (localMakespan > S.makespan) S.makespan = localMakespan;

  /* 碰撞前空间网格桶时序强对齐：用当帧物理移动后的最新真实坐标重建空间哈希分布 (O(N) 极速重建) */
  rebuildGrid(S);

  /* 填充紧凑物理连续热数据池（L1 流式预取加速，消除 separate 内层跨 Cacheline 跳表） */
  if ((int)S.hotAgents.size() < (int)S.order.size()) S.hotAgents.resize(S.order.size());
  const int nAlive = (int)S.order.size();
  auto packAgent = [&](int oi) {
    const int idx = S.order[oi];
    const auto& a = S.agents[idx];
    auto& h = S.hotAgents[oi];
    h.x = a.x; h.y = a.y;

    /* 预归一化单位矢量（若静止则采样基础场流），在 separate 内层实现纯点积零开方 */
    float vx = a.vx, vy = a.vy;
    float spd2 = vx * vx + vy * vy;
    if (spd2 > 1e-4f) {
      float inv = fast_inv_sqrt(spd2);
      h.dirX = vx * inv; h.dirY = vy * inv;
    } else {
      const int cb = S.agentCell[idx];
      h.dirX = S.fields[a.field].dirX[cb];
      h.dirY = S.fields[a.field].dirY[cb];
    }

    h.group=(uint32_t(a.corr)+1u)*MAX_FIELDS+uint32_t(a.field);
    h.agentIdx=idx;
  };
  forEachAgent(nAlive, packAgent);

  /* 【裁决 1 & 4 终审升华】：连续流线保真切向投影与真实物理受困结算算子
     1. 彻底废除 a.x=prx / a.y=pry 回滚与 a.v*=0.5f 速度断崖。
     2. 仅在合位移存在明显逆流分量时，将其投影至等势流线切向，消除倒退并保留解穿透自由度。
     3. 在所有物理力结算后，严格根据真实净位移驱动 stuckT 状态机，根除发呆。 */
  auto settleAgent = [&](int oi) {
    const int idx = S.order[oi];
    auto& a = S.agents[idx];
    if (a.dead) return;
    Field& F = S.fields[a.field];
    const int cell = S.id(S.clampC(a.x), S.clampR(a.y));
    const float fdx = S.fields[a.field].dirX[cell];
    const float fdy = S.fields[a.field].dirY[cell];
    const float flen2 = fdx*fdx + fdy*fdy;

    if (flen2 > 1e-4f) {
      // 走廊内部骑手受闭式推进保护，免除自由场流的逆流切向修正，防止被强拉回 prx
      if (a.corr < 0) {
        const float dx = a.x - a.prx;
        const float dy = a.y - a.pry;
        const float dot = dx * fdx + dy * fdy;

        // 仅在自由个体出现真实的宏观逆流倾向 (dot < -0.002f) 时，进行无回滚的正交切向投影
        if (dot < -0.002f) {
          // 沿流向法线 (切向) 投影：消除负流向位移，将动能无损导入横向避让
          const float normX = -fdy, normY = fdx;
          const float lat = dx * normX + dy * normY;

          // 投影后坐标：保留帧初基准加上纯横向切向分量
          float candX = a.prx + normX * lat;
          float candY = a.pry + normY * lat;
          const int candCell = S.id(S.clampC(candX), S.clampR(candY));
          if (!S.blocked[candCell]) {
            a.x = std::max(0.6f, std::min(S.w - 0.6f, candX));
            a.y = std::max(0.6f, std::min(S.h - 0.6f, candY));
          }
          // 消除负向速度投影，保持切向滑动速度，绝不砍半 a.v
          const float vDot = a.vx * fdx + a.vy * fdy;
          if (vDot < 0.f) {
            a.vx -= vDot * fdx;
            a.vy -= vDot * fdy;
          }
        }
      }
    }

    /* 连续圆盘-AABB墙体解穿透保障（确保贴墙安全净空） */
    if (S.flagResolveWall) resolveAgentWallCollision(S, a, 0.22f);

    /* 【真实因果闭环】：结算当帧最终物理实际净位移 */
    const float moveX = a.x - a.prx;
    const float moveY = a.y - a.pry;
    const float actualMove = std::sqrt(moveX * moveX + moveY * moveY);
    const float curCost = F.cost[cell];

    // 更新自驱动速度与真实里程统计：平滑低通滤波，解耦几何位移与自驱动航向，根除振荡反馈
    if (a.corr < 0) {
      const float maxAllowedSpd = a.speed * ft * 1.25f;
      float targetVx = moveX, targetVy = moveY;
      if (actualMove > maxAllowedSpd && actualMove > 1e-6f) {
        const float invMove = maxAllowedSpd / actualMove;
        targetVx = moveX * invMove; targetVy = moveY * invMove;
      }
      // 80% 保留平滑历史航向，20% 吸收几何净位移，彻底切断外部排斥力引发的闭环自激震荡
      a.vx = a.vx * 0.80f + targetVx * 0.20f;
      a.vy = a.vy * 0.80f + targetVy * 0.20f;
      a.travel += std::fabs(targetVx) + std::fabs(targetVy);
    }

    // 【全新受困状态机】：以真实实际净位移为唯一铁律
    if (curCost < 3.5f) {
      // 终点吸收与排队汇聚区：豁免受困
      a.stuckT = 0;
      a.slowT = 0;
    } else if (actualMove > 0.010f) {
      // 实体处于真实位移推进状态：快速衰减清零
      a.stuckT = std::max(0, a.stuckT - 3);
      a.slowT = 0;
    } else {
      // 实体位移停滞：严密累积受困计数（即使标量速度非零，只要位置没动就算停滞）
      a.stuckT++;
      a.slowT++;

      // 若卡在走廊中不动超过 15 帧，立即脱离走廊重回自由流场
      if (a.corr >= 0 && a.stuckT > 15) {
        a.corr = -1;
        a.releaseT = S.tick;
        a.stuckT = 0;
      }

      // 智能破局脱困（Smarter Anti-Stall）：若停滞超过 10 帧，激活全向安全开阔面探测
      if (a.stuckT > 10 && flen2 > 1e-4f) {
        // 1. 每 16 帧周期性轮转探测侧向（打破单一静态哈希带来的死循环锁死）
        const float sign = (((uint32_t)idx * 2654435761u ^ ((uint32_t)S.tick >> 4)) & 1) ? 1.0f : -1.0f;
        const float perpX = -fdy * sign;
        const float perpY =  fdx * sign;
        const float probeX = a.x + perpX * 0.40f;
        const float probeY = a.y + perpY * 0.40f;

        bool kicked = false;
        // 严格探测侧向无墙才施加冲量，杜绝踹墙与同伴连锁震荡
        if (!S.blocked[S.id(S.clampC(probeX), S.clampR(probeY))]) {
          a.ix += perpX * 0.045f * ft;
          a.iy += perpY * 0.045f * ft;
          a.v = std::max(a.v, a.speed * 0.70f);
          kicked = true;
        } else {
          // 另一侧探测
          const float altX = a.x - perpX * 0.40f;
          const float altY = a.y - perpY * 0.40f;
          if (!S.blocked[S.id(S.clampC(altX), S.clampR(altY))]) {
            a.ix -= perpX * 0.045f * ft;
            a.iy -= perpY * 0.045f * ft;
            a.v = std::max(a.v, a.speed * 0.70f);
            kicked = true;
          }
        }

        // 2. 针对 L 型/两面墙死角内凹盲端（Concave Pocket Corner）：沿角平分线主动弹射出坑
        if (!S.wallMask.empty() && a.stuckT > 20) {
          const uint8_t tm = S.wallMask[cell];
          float cornerPushX = 0.f, cornerPushY = 0.f;
          if ((tm & 1) && (tm & 4)) { cornerPushX = 1.0f; cornerPushY = 1.0f; }       // 左下夹角 -> 往右上推
          else if ((tm & 1) && (tm & 8)) { cornerPushX = 1.0f; cornerPushY = -1.0f; }  // 左上夹角 -> 往右下推
          else if ((tm & 2) && (tm & 4)) { cornerPushX = -1.0f; cornerPushY = 1.0f; }  // 右下夹角 -> 往左上推
          else if ((tm & 2) && (tm & 8)) { cornerPushX = -1.0f; cornerPushY = -1.0f; } // 右上夹角 -> 往左下推

          if (cornerPushX != 0.f || cornerPushY != 0.f) {
            a.ix += cornerPushX * 0.065f * ft;
            a.iy += cornerPushY * 0.065f * ft;
            a.v = std::max(a.v, a.speed * 0.75f);
          }
        }
      }
    }
  };
  // Separation reads the immutable snapshot in hotAgents. Once an
  // actor's correction is known, its finalization touches that actor
  // only. Fuse the two passes without changing the snapshot.
  separate(S,ft,settleAgent);
}

static int spawnOne(Sim& S, float x, float y, int field){
  Field& F = S.fields[field];
  const int v = S.id(S.clampC(x), S.clampR(y));
  if (S.blocked[v] || F.dist[v] >= IINF) return -1;                 /* 密封口袋拒生 */
  Agent a{};
  a.x = x + 0.20f + S.rng.next() * 0.60f;
  a.y = y + 0.20f + S.rng.next() * 0.60f;
  a.prx = a.x; a.pry = a.y; a.vx = a.vy = 0;
  a.speed = 0.05f + S.rng.next() * 0.025f;
  a.emaX = a.x; a.emaY = a.y; a.slowX = a.x; a.slowY = a.y;
  a.stuckT = a.slowT = 0; a.corr = -1; a.field = field; a.dead = false;
  a.spawnTick = S.tick; a.travel = 0;
  a.optimal = F.cost[v];
  S.agents.push_back(a);
  S.gridValid = false;
  return (int)S.agents.size() - 1;
}

static void spawnUniform(Sim& S, int n){
  Field& F = S.fields[0];
  std::vector<int32_t> cells;
  // 严格终点安全距离过滤：禁止实体直接出生在终点大广场及近邻区（小地图>=10格，超大地图>=150格，且Cost>=15.0f）
  const float gx = (float)F.gx, gy = (float)F.gy;
  const float minDistanceSq = (S.w > 1000) ? (150.0f * 150.0f) : (10.0f * 10.0f);
  const float minCost = (S.w > 1000) ? 80.0f : 15.0f;
  for (int x = 2; x < S.w - 2; x++) for (int y = 1; y < S.h - 1; y++) {
    const int v = S.id(x, y);
    if (!S.blocked[v] && F.dist[v] < IINF && F.cost[v] >= minCost) {
      float ddx = (float)x - gx, ddy = (float)y - gy;
      if (ddx*ddx + ddy*ddy >= minDistanceSq) {
        cells.push_back(v);
      }
    }
  }
  // 兜底保底：若满足高门槛的格位较少，则放宽至所有非障碍可达格
  if (cells.size() < 100) {
    for (int x = 2; x < S.w - 2; x++) for (int y = 1; y < S.h - 1; y++) {
      const int v = S.id(x, y);
      if (!S.blocked[v] && F.dist[v] < IINF && F.cost[v] >= 5.0f) cells.push_back(v);
    }
  }
  for (int k = 0; k < n && !cells.empty(); k++) {
    const int v = cells[S.rng.irange(0, (int)cells.size() - 1)];
    spawnOne(S, (float)(v % S.w), (float)(v / S.w), 0);
  }
  S.gridValid = false;
}

static void resetActors(Sim& S) {
  S.agents.clear();
  S.extents.extents.clear(); // Actor indices are reused. Preserve the enable flag only.
  S.gridValid = false;
  S.arrived = S.lost = 0; S.midEntry = 0;
  S.travelSum = S.optimalSum = 0; S.makespan = 0;
}

static void scenarioBuild(Sim& S, const char* name){
  resetActors(S);
  S.tick = 0;
  S.lastCorrRebuild = 0;
  S.mapDirty = false;
  S.corrDirty = true;
  S.opsField = S.opsSep = S.opsCorr = 0;
  // resizeMap retains storage on equal-sized maps. Discard the old topology
  // even when the new scenario starts in flow mode and defers extraction.
  for (int i=0; i<S.nFields; ++i) {
    auto& f = S.fields[i];
    f.gx = f.gy = -1;
    if (!f.corrs.empty()) std::fill(f.cellCorr.begin(), f.cellCorr.end(), -1);
    f.corrs.clear();
    f.activeCorrs.clear();
  }
  S.nFields = 1;
  Field& F = S.fields[0];
  const std::string nm = name;

  if (nm.find("ultra") != std::string::npos || nm.find("600x") != std::string::npos) {
    /* ultra600x：20倍于 mega30x (2560×1440，368.6万格)，障碍物占比严格 41.68% (原 10.42% 的 4 倍) */
    resizeMap(S, 2560, 1440);
    genUltra600xMap(S);
    computeField(S, F);
    const int g = findOpen(S, F, F.gx, F.gy, 24);
    if (g >= 0 && g != S.id(F.gx,F.gy)) { F.gx = g % S.w; F.gy = g / S.w; computeField(S, F); }
    if (S.flagCorr) rebuildCorridors(S);
    spawnUniform(S, 50000);
    return;
  }

  if (nm.find("mega") != std::string::npos) {
    /* mega30x：36倍超大地图 (576×324，186,624格) 多障碍网络 */
    resizeMap(S, 576, 324);
    genMegaMultiObstacles(S);
    computeField(S, F);
    const int g = findOpen(S, F, F.gx, F.gy, 12);
    if (g >= 0 && g != S.id(F.gx,F.gy)) { F.gx = g % S.w; F.gy = g / S.w; computeField(S, F); }
    if (S.flagCorr) rebuildCorridors(S);
    spawnUniform(S, 50000);
    return;
  }

  resizeMap(S, 96, 54);
  if (nm == "oppose2k") {
    /* oppose2k：东西双向迎面对冲场景（双阵营各 1000 人在中央主干道对冲穿插） */
    std::fill(S.blocked.begin(), S.blocked.end(), (uint8_t)0);
    borderWalls(S);
    for (int x = 12; x < S.w - 12; x++) {
      for (int y = 1; y < 16; y++) S.blocked[S.id(x, y)] = 1;
      for (int y = S.h - 17; y < S.h - 1; y++) S.blocked[S.id(x, y)] = 1;
    }
    recountOpen(S);
    S.nFields = 2;
    S.fields[0].gx = S.w - 4; S.fields[0].gy = S.h / 2;
    computeField(S, S.fields[0]);
    S.fields[1].gx = 4; S.fields[1].gy = S.h / 2;
    computeField(S, S.fields[1]);

    if (S.flagCorr) rebuildCorridors(S);
    for (int i = 0; i < 1000; i++) {
      float sx = 3.f + S.rng.next() * 18.f;
      float sy = 18.f + S.rng.next() * 18.f;
      spawnOne(S, sx, sy, 0);
    }
    for (int i = 0; i < 1000; i++) {
      float sx = (float)(S.w - 21) + S.rng.next() * 18.f;
      float sy = 18.f + S.rng.next() * 18.f;
      spawnOne(S, sx, sy, 1);
    }
    return;
  } else if (nm == "cross2k") {
    /* cross2k：十字立体对穿场景（队伍 0 东西对穿，队伍 1 南北对穿，中央十字路口交汇） */
    std::fill(S.blocked.begin(), S.blocked.end(), (uint8_t)0);
    borderWalls(S);
    for (int x = 4; x < S.w - 4; x++) {
      for (int y = 4; y < S.h - 4; y++) {
        const bool inCrossX = (y >= S.h / 2 - 8 && y <= S.h / 2 + 8);
        const bool inCrossY = (x >= S.w / 2 - 12 && x <= S.w / 2 + 12);
        if (!inCrossX && !inCrossY && (x % 4 != 0 || y % 4 != 0)) {
          S.blocked[S.id(x, y)] = 1;
        }
      }
    }
    recountOpen(S);
    S.nFields = 2;
    S.fields[0].gx = S.w - 4; S.fields[0].gy = S.h / 2;
    computeField(S, S.fields[0]);
    S.fields[1].gx = S.w / 2; S.fields[1].gy = S.h - 4;
    computeField(S, S.fields[1]);

    if (S.flagCorr) rebuildCorridors(S);
    for (int i = 0; i < 1000; i++) {
      float sx = 4.f + S.rng.next() * 14.f;
      float sy = (float)(S.h / 2 - 6) + S.rng.next() * 12.f;
      spawnOne(S, sx, sy, 0);
    }
    for (int i = 0; i < 1000; i++) {
      float sx = (float)(S.w / 2 - 9) + S.rng.next() * 18.f;
      float sy = 4.f + S.rng.next() * 10.f;
      spawnOne(S, sx, sy, 1);
    }
    return;
  } else if (nm == "extreme2k") {
    int tries = 0;
    do { genExtreme(S); computeField(S, F); } while (F.readiness < 0.55f && ++tries < 6);
  } else if (nm == "open2k") {
    genOpen(S); computeField(S, F);
  } else if (nm == "maze2k") {
    int tries = 0;
    do { genMaze(S); computeField(S, F); } while (F.readiness < 0.55f && ++tries < 6);
  } else {                                          /* rooms2k 默认 */
    int tries = 0;
    do {
      genWalls(S);
      F.gx = S.w - 8; F.gy = S.h / 2;
      computeField(S, F);
      const int g = findOpen(S, F, S.w - 8, S.h / 2, 10);
      if (g < 0 || g == S.id(F.gx,F.gy)) continue;
      F.gx = g % S.w; F.gy = g / S.w;
      computeField(S, F);
    } while (F.readiness < 0.55f && ++tries < 25);
  }
  if (nm == "extreme2k" || nm == "open2k" || nm == "maze2k") {
    const int g = findOpen(S, F, F.gx, F.gy, 6);
    if (g >= 0 && g != S.id(F.gx,F.gy)) { F.gx = g % S.w; F.gy = g / S.w; computeField(S, F); }
  }
  if (S.flagCorr) rebuildCorridors(S);
  spawnUniform(S, 2000);
}

} /* namespace cfx */

/* ==================== C ABI（游戏/cgo/WASM 接入面） ==================== */
extern "C" {

void* cfx_create(int w, int h){
  auto* S = new cfx::Sim();
  S->w = w; S->h = h; S->V = w * h;
  S->blocked.assign(S->V, 0);
  S->clearance.assign(S->V, 1);
  S->wallMask.assign(S->V, 0);
  S->grid.assign(S->V, {0, 0, 0});
  S->activeCells.clear();
  S->agentCell.clear();
  S->fields[0].prepare(S->V);
  S->nFields = 1;
  S->rng.seed(777);
  return S;
}
void  cfx_destroy(void* p){ cfx_extents_cleanup(p); delete (cfx::Sim*)p; }
void  cfx_seed(void* p, uint32_t s){ ((cfx::Sim*)p)->rng.seed(s); }
int   cfx_get_width(void* p){ return ((cfx::Sim*)p)->w; }
int   cfx_get_height(void* p){ return ((cfx::Sim*)p)->h; }

int  cfx_scenario(void* p, const char* name){ cfx::scenarioBuild(*(cfx::Sim*)p, name);
  return (int)((cfx::Sim*)p)->agents.size(); }
void cfx_clear_agents(void* p){
  auto& S = *(cfx::Sim*)p;
  cfx::resetActors(S);
  cfx::clearRiders(S);
}
int  cfx_spawn(void* p, float x, float y, int field){
  auto* S=(cfx::Sim*)p; if (field<0||field>=S->nFields) return -1; return cfx::spawnOne(*S,x,y,field); }
int  cfx_spawn_mass(void* p, int n){ cfx::spawnUniform(*(cfx::Sim*)p, n);
  return (int)((cfx::Sim*)p)->agents.size(); }

void cfx_set_goal(void* p, int field, int x, int y){
  auto* S=(cfx::Sim*)p;
  if (field<0||field>=cfx::MAX_FIELDS) return;
  if (!S->inb(x,y)) return;
  // Exposing a nonconsecutive slot also exposes preceding slots to the
  // heat map, agent, and corridor APIs.
  for (int j=S->nFields;j<=field;++j) {
    // Equal-sized scenario changes may leave a formerly used slot.
    // A skipped slot must always present an empty, unreachable field.
    if (j<field) S->fields[j]=cfx::Field{};
    S->fields[j].prepare(S->V);
  }
  if (field>=S->nFields) S->nFields = field+1;
  auto& F = S->fields[field];
  F.gx=x; F.gy=y;
  cfx::computeField(*S, F); S->corrDirty = true;
}
void cfx_agent_set_field(void* p, int agentId, int field){
  auto* S=(cfx::Sim*)p;
  if (agentId<0||agentId>=(int)S->agents.size()||field<0||field>=S->nFields) return;
  S->agents[agentId].field = field; S->agents[agentId].corr = -1;
}
void cfx_set_blocked(void* p, int x, int y, int b){
  auto* S=(cfx::Sim*)p; if(!S->inb(x,y)) return;
  const uint8_t newVal = b ? 1 : 0;
  const int v = S->id(x, y);
  if (S->blocked[v] != newVal) {
    S->blocked[v] = newVal;
    S->mapDirty = true;
    S->maskReady = false;
    S->corrDirty = true;
  }
}
void cfx_set_blocked_brush(void* p, int cx, int cy, int rad, int b){
  auto* S=(cfx::Sim*)p;
  bool changed = false;
  const uint8_t newVal = b ? 1 : 0;
  for (int dy = -rad; dy <= rad; dy++) {
    for (int dx = -rad; dx <= rad; dx++) {
      if (dx*dx + dy*dy <= rad*rad) {
        const int x = cx + dx, y = cy + dy;
        if (S->inb(x, y)) {
          const int v = S->id(x, y);
          if (S->blocked[v] != newVal) {
            S->blocked[v] = newVal;
            changed = true;
          }
        }
      }
    }
  }
  if (changed) {
    S->mapDirty = true;
    S->maskReady = false;
    S->corrDirty = true;
  }
}
void cfx_set_flag(void* p, const char* key, int v){
  auto* S=(cfx::Sim*)p; const std::string k=key;
  if (k=="corr") {
    if (S->flagCorr && !v) {
      cfx::clearRiders(*S);
      for (auto& a : S->agents) { a.corr = -1; a.releaseT = -9999; }
    } else if (!S->flagCorr && v && S->corrDirty) {
      // A pending brush must rebuild the field first, on the next step.
      if (S->mapDirty) S->lastCorrRebuild = S->tick - 15;
      else if (S->fields[0].gx >= 0) cfx::rebuildCorridors(*S);
    }
    S->flagCorr=v;
  } else if (k=="closedq") {
    if (S->flagClosedQ && !v && S->flagCorr) cfx::clearRiders(*S);
    S->flagClosedQ=v;
  }
  else if (k=="wall_resolve") S->flagResolveWall=v;
}

void cfx_step(void* p, float dtMs){ cfx::step(*(cfx::Sim*)p, dtMs); }

int cfx_agent_count(void* p){
  auto* S=(cfx::Sim*)p; int n=0; for (auto& a:S->agents) if(!a.dead) n++; return n;
}
/* 导出存活个体：pos=[x0,y0,x1,y1,...]，st 高4位=field_id(0..15)，位0=在廊，位1=深困 */
int cfx_copy_positions(void* p, float* pos, uint8_t* st, int cap){
  auto* S=(cfx::Sim*)p; int n=0;
  for (auto& a : S->agents) {
    if (a.dead) continue;
    if (n >= cap) break;
    pos[n*2] = a.x; pos[n*2+1] = a.y;
    uint8_t s = (uint8_t)((a.field & 0x0F) << 4);
    if (a.corr >= 0) s |= 1;
    if (a.stuckT > 240) s |= 2;
    st[n] = s; n++;
  }
  return n;
}
int cfx_map_bitmap(void* p, uint8_t* out){
  auto* S=(cfx::Sim*)p; std::memcpy(out, S->blocked.data(), S->V); return S->V;
}
/* 诊断导出：每存活个体 5×float32 = x,y,corr,cost,stuckT */
int cfx_debug_agents(void* p, float* out, int cap){
  auto* S=(cfx::Sim*)p; int n=0;
  for (auto& a : S->agents) {
    if (a.dead || n>=cap) continue;
    auto& F = S->fields[a.field];
    const int cell = S->id(S->clampC(a.x), S->clampR(a.y));
    out[n*5]=a.x; out[n*5+1]=a.y; out[n*5+2]=(float)a.corr;
    out[n*5+3]=F.cost[cell]; out[n*5+4]=(float)a.stuckT; n++;
  }
  return n;
}
/* 诊断导出：走廊 c 的几何 + 队首 5 成员 prog */
int cfx_debug_corr(void* p, int ci, float* out){
  auto* S=(cfx::Sim*)p;
  if (S->nFields<1 || ci<0 || ci>=(int)S->fields[0].corrs.size()) return 0;
  auto& c = S->fields[0].corrs[ci];
  out[0]=c.x0; out[1]=c.y0; out[2]=c.x1; out[3]=c.y1;
  out[4]=c.axis; out[5]=c.dir; out[6]=c.len; out[7]=c.w;
  out[8]=(float)c.members.size();
  std::vector<std::pair<float,int>> mp;  /* (prog, agentIdx) 队首在前 */
  for (const auto& r : c.members) {
    if (r.idx < 0 || r.idx >= (int)S->agents.size()) continue; /* 防御：clear 后残留引用不解引用 */
    auto& a = S->agents[r.idx];
    if (!a.dead) mp.push_back({r.prog, r.idx});
  }
  std::sort(mp.begin(), mp.end(), [](auto&a, auto&b){return a.first>b.first;});
  for (int i=0; i<5 && i<(int)mp.size(); i++){
    auto& a = S->agents[mp[i].second];
    out[9+i*3]=mp[i].first; out[10+i*3]=a.x; out[11+i*3]=a.y;
  }
  return 24;
}
int cfx_field_heat(void* p, int field, uint8_t* out){
  auto* S=(cfx::Sim*)p; if (field<0||field>=S->nFields) return 0;
  auto& F = S->fields[field];
  float mx = 1;
  for (int i=0;i<S->V;i++) if (F.dist[i]<cfx::IINF && F.cost[i]>mx) mx = F.cost[i];
  for (int i=0;i<S->V;i++){
    if (S->blocked[i]) out[i]=0;
    else if (F.dist[i]>=cfx::IINF) out[i]=255;
    else out[i]=(uint8_t)std::min(254.0f, F.cost[i]/mx*254.0f);
  }
  return S->V;
}
/* 走廊导出：优先导出活跃走廊，每廊 6×int32 = x0,y0,x1,y1,kind（kind=axis==0?±1:±2）,members */
int cfx_corridors(void* p, int field, int32_t* out, int cap){
  auto* S=(cfx::Sim*)p; if (field<0||field>=S->nFields) return 0;
  auto& F = S->fields[field]; int n=0;
  if (!F.activeCorrs.empty()) {
    for (int ci : F.activeCorrs) {
      if (n >= cap) break;
      if (ci < 0 || ci >= (int)F.corrs.size()) continue;
      auto& c = F.corrs[ci];
      int alive = 0; for (const auto& r : c.members) if (r.idx >= 0 && r.idx < (int)S->agents.size() && !S->agents[r.idx].dead) alive++;
      if (alive == 0) continue;
      out[n*6]=c.x0; out[n*6+1]=c.y0; out[n*6+2]=c.x1; out[n*6+3]=c.y1;
      int kind = c.dir;
      if (c.axis == 1) kind = c.dir * 2;
      else if (c.axis == 2) kind = c.dir * 3;
      else if (c.axis == 3) kind = c.dir * 4;
      out[n*6+4]=kind; out[n*6+5]=alive; n++;
    }
  } else {
    for (auto& c : F.corrs) {
      if (n >= cap) break;
      out[n*6]=c.x0; out[n*6+1]=c.y0; out[n*6+2]=c.x1; out[n*6+3]=c.y1;
      int kind = c.dir;
      if (c.axis == 1) kind = c.dir * 2;
      else if (c.axis == 2) kind = c.dir * 3;
      else if (c.axis == 3) kind = c.dir * 4;
      out[n*6+4]=kind; out[n*6+5]=(int)c.members.size(); n++;
    }
  }
  return n;
}
int cfx_stats(void* p, char* buf, int cap){
  auto* S=(cfx::Sim*)p;
  int alive=0, stuck=0;
  for (auto& a:S->agents){ if(a.dead)continue; alive++; if(a.stuckT > 240) stuck++; }
  const float csr = S->agents.empty()?0:100.f*S->arrived/(S->arrived+alive+S->lost);
  const float stretch = S->optimalSum>0 ? S->travelSum/S->optimalSum : 0;
  return std::snprintf(buf, cap,
    "{\"tick\":%d,\"alive\":%d,\"arrived\":%d,\"lost\":%d,\"stuck\":%d,"
    "\"csr\":%.1f,\"stretch\":%.3f,\"makespan\":%d,\"midEntry\":%lld,"
    "\"opsField\":%lld,\"opsSep\":%lld,\"opsCorr\":%lld,"
    "\"corr\":%d,\"closedQ\":%d,\"corrN\":%d,\"readiness\":%.2f,"
    "\"gx\":%d,\"gy\":%d}",
    S->tick, alive, S->arrived, S->lost, stuck, csr, stretch, S->makespan,
    (long long)S->midEntry,
    (long long)S->opsField, (long long)S->opsSep, (long long)S->opsCorr,
    S->flagCorr, S->flagClosedQ,
    S->nFields>0?(int)S->fields[0].corrs.size():0,
    S->nFields>0?S->fields[0].readiness:0,
    S->nFields>0?S->fields[0].gx:0, S->nFields>0?S->fields[0].gy:0);
}

/* ---- extents 模块专用只读访问器（纯 C ABI、零开销直读）：替代 SimHeader 内存布局窥探，
   彻底消灭严格别名 UB 与 Sim 字段重排即静默读错的风险。仅冷路径查询使用，引擎热循环零调用 ---- */
void cfx_sim_wh(void* p, int* outW, int* outH){
  auto* S = (cfx::Sim*)p; if (outW) *outW = S->w; if (outH) *outH = S->h;
}
int cfx_sim_blocked_at(void* p, int cellIdx){
  auto* S = (cfx::Sim*)p;
  if (cellIdx < 0 || cellIdx >= (int)S->blocked.size()) return 1; /* 越界一律视为阻挡 */
  return (int)S->blocked[cellIdx];
}
int cfx_sim_clearance_at(void* p, int cellIdx){
  auto* S = (cfx::Sim*)p;
  if (cellIdx < 0 || cellIdx >= (int)S->clearance.size()) return 1; /* 无净空数据按 1x1 基准，与原 .empty()?1 语义一致 */
  return (int)S->clearance[cellIdx];
}

} /* extern "C" */
