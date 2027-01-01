/* ==================== 流体引擎可视化服务器（纯流体 1M 网页实测） ====================
 * SIMD 密度场 + 按质量分层采样 + 共享只读 SSE 快照。构建见 README.md。
 */
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <chrono>
#include <string>
#include <vector>
#include <algorithm>
#include <memory>
#include <condition_variable>
#include <charconv>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <thread>
#include <mutex>
#include <atomic>
#include <immintrin.h>
#include "cfx_core.cpp"
#include "../sdk/src/mass_grid.hpp"

using namespace cfx;

/* ---------- SIMD 引擎核心（自 fluid_field_v04_simd.cpp 提取，v0.4 物理+墙滑） ---------- */
struct ThreadBuf {
  std::vector<float> rhoA, rhoS, pre, zero, ahead;
  int W = 0;
  void init(int w) {
    W = w;
    if (!rhoA.empty()) return;
    rhoA.assign((size_t)7 * W, 0.f);
    rhoS.assign((size_t)5 * W, 0.f);
    pre.assign((size_t)12 * W, 0.f);
    zero.assign((size_t)W, 0.f);
    ahead.resize(W);
  }
  float* rhoARow(int r) { return rhoA.data() + (size_t)(r % 7) * W; }
  float* rhoSRow(int r) { return rhoS.data() + (size_t)(r % 5) * W; }
  float* preRow(int r, int k) { return pre.data() + ((size_t)(r % 3) * 4 + (size_t)k) * W; }
  const float* zeroRow() const { return zero.data(); }
};

/* ---- 舞台 1：goal 吸收（行向量化，双精度分道累加）。写 rhoA 缓冲行，返回本行吸收质量 ---- */
static double absorbRow(const float* __restrict rhoRow, const float* __restrict costRow,
                        float* __restrict dstRow, int W, int y,
                        float gx, float gy, float rad2) {
  const float dyv = (float)y + 0.5f - gy;   /* 原版 y + 0.5f - gy 逐位同构 */
  const __m256 v1e9 = _mm256_set1_ps(1e-9f), v1 = _mm256_set1_ps(1.0f), v38 = _mm256_set1_ps(3.8f);
  const __m256 v05 = _mm256_set1_ps(0.5f), vgx = _mm256_set1_ps(gx);
  const __m256 vdy = _mm256_set1_ps(dyv), vrad2 = _mm256_set1_ps(rad2);
  const __m256i lane = _mm256_setr_epi32(0, 1, 2, 3, 4, 5, 6, 7);
  const __m256 vzero = _mm256_setzero_ps();
  __m256d ad0 = _mm256_setzero_pd(), ad1 = _mm256_setzero_pd();
  int x = 0;
  for (; x + 8 <= W; x += 8) {
    const __m256 vr = _mm256_loadu_ps(rhoRow + x);
    const __m256 vc = _mm256_loadu_ps(costRow + x);
    /* dx = (float)x + 0.5f - gx（逐位同构） */
    const __m256 vdx = _mm256_sub_ps(
      _mm256_add_ps(_mm256_cvtepi32_ps(_mm256_add_epi32(_mm256_set1_epi32(x), lane)), v05), vgx);
    /* d2 = fma(dy, dy, dx*dx) —— 原版二进制实测收缩方向（dy 积融合） */
    const __m256 vd2 = _mm256_fmadd_ps(vdy, vdy, _mm256_mul_ps(vdx, vdx));
    const __m256 mAct = _mm256_cmp_ps(vr, v1e9, _CMP_GT_OS);
    const __m256 mAbs = _mm256_and_ps(mAct, _mm256_or_ps(
      _mm256_cmp_ps(vc, v1, _CMP_LE_OQ),
      _mm256_and_ps(_mm256_cmp_ps(vc, v38, _CMP_LE_OQ),
                    _mm256_cmp_ps(vd2, vrad2, _CMP_LT_OQ))));
    _mm256_storeu_ps(dstRow + x, _mm256_blendv_ps(vr, vzero, mAbs));
    const __m256 vpart = _mm256_and_ps(vr, mAbs);
    ad0 = _mm256_add_pd(ad0, _mm256_cvtps_pd(_mm256_castps256_ps128(vpart)));
    ad1 = _mm256_add_pd(ad1, _mm256_cvtps_pd(_mm256_extractf128_ps(vpart, 1)));
  }
  double loc = 0;
  {
    double e[4]; _mm256_storeu_pd(e, ad0);
    loc = ((e[0] + e[1]) + e[2]) + e[3];
    _mm256_storeu_pd(e, ad1);
    loc = (loc + e[0] + e[1]) + e[2] + e[3];
  }
  for (; x < W; x++) {
    const float r = rhoRow[x];
    dstRow[x] = r;
    if (r <= 1e-9f) continue;
    const float c = costRow[x];
    if (c <= 1.0f) { dstRow[x] = 0.f; loc += (double)r; continue; }
    if (c <= 3.8f) {
      const float dx = x + 0.5f - gx;
      const float d2 = fmaf(dyv, dyv, dx * dx);   /* 原版收缩点逐位镜像 */
      if (d2 < rad2) { dstRow[x] = 0.f; loc += (double)r; }
    }
  }
  return loc;
}

/* ---- 舞台 2：3×3 平滑（9 项左折叠 × 1/9，原版无收缩，逐位同构） ---- */
static void smoothRow(const float* __restrict A, const float* __restrict B, const float* __restrict C,
                       float* __restrict dst, int W) {
  const __m256 v19 = _mm256_set1_ps(1.0f / 9.0f);
  int x = 1;
  for (; x + 8 <= W - 1; x += 8) {
    __m256 t = _mm256_loadu_ps(A + x - 1);
    t = _mm256_add_ps(t, _mm256_loadu_ps(A + x));
    t = _mm256_add_ps(t, _mm256_loadu_ps(A + x + 1));
    t = _mm256_add_ps(t, _mm256_loadu_ps(B + x - 1));
    t = _mm256_add_ps(t, _mm256_loadu_ps(B + x));
    t = _mm256_add_ps(t, _mm256_loadu_ps(B + x + 1));
    t = _mm256_add_ps(t, _mm256_loadu_ps(C + x - 1));
    t = _mm256_add_ps(t, _mm256_loadu_ps(C + x));
    t = _mm256_add_ps(t, _mm256_loadu_ps(C + x + 1));
    _mm256_storeu_ps(dst + x, _mm256_mul_ps(t, v19));
  }
  auto cell = [&](int xx) {
    const int x0 = xx > 0 ? xx - 1 : xx, x2 = xx + 1 < W ? xx + 1 : xx;
    dst[xx] = (A[x0] + A[xx] + A[x2] + B[x0] + B[xx] + B[x2] +
               C[x0] + C[xx] + C[x2]) * (1.0f / 9.0f);
  };
  cell(0);
  for (; x < W; x++) cell(x);
}

/* ---- 舞台 3 标量边缘：pre 单格（FMA 收缩点逐位镜像原版二进制） ---- */
static inline void preCellScalar(int x, const float* occupancy,
    const float* __restrict rhoA_c, const float* __restrict rhoS_m, const float* __restrict rhoS_c,
    const float* __restrict rhoS_p, const float* __restrict dirX, const float* __restrict dirY,
    const float* __restrict cost, const uint8_t* __restrict flags,
    float* __restrict stayD, float* __restrict cornerD, float* __restrict sgnXD, float* __restrict vertD,
    int W, int c, int H, float kSteer, float occCoef, float ft) {
  stayD[x] = cornerD[x] = sgnXD[x] = vertD[x] = 0.f;
  const float r = rhoA_c[x];
  if (r <= 1e-9f) { stayD[x] = r; return; }
  const float occ = 0.5f * occupancy[x];
  const float occF = std::max(0.25f, 1.0f - std::min(0.75f, occ * occCoef));
  const float sp = 0.0625f * occF * ft;
  float dirx = dirX[x], diry = dirY[x];
  const uint8_t fl = flags[x];
  const bool fL = (fl & 1) != 0, fR = (fl & 2) != 0, fU = (fl & 4) != 0, fD = (fl & 8) != 0;
  if (x > 0 && x + 1 < W && c > 0 && c + 1 < H && cost[x] >= 4.0f) {
    const float gX = (rhoS_c[x + 1] - rhoS_c[x - 1]) * 0.5f;
    const float gY = (rhoS_p[x] - rhoS_m[x]) * 0.5f;
    /* 原版收缩镜像：latG = gX·(-diry) + gY·dirx（首积融合进 fnmadd，次积独立舍入） */
    const float latG = fmaf(-gX, diry, gY * dirx);
    const float t = kSteer * latG;
    const float bx = fmaf(t, diry, dirx);      /* dirx - t·(-diry) */
    const float by = fmaf(-t, dirx, diry);     /* diry - t·dirx */
    const float bl = std::sqrt(fmaf(bx, bx, by * by));
    if (bl > 1e-6f) { dirx = bx / bl; diry = by / bl; }
  }
  float outX = std::fabs(dirx) * sp * r;
  float outY = std::fabs(diry) * sp * r;
  const float total = outX + outY;
  if (total > r) { const float k = r / total; outX *= k; outY *= k; }
  stayD[x] = r - outX - outY;
  const bool xp = dirx > 0.f, yp = diry > 0.f;
  const bool hOK = xp ? fR : fL;   /* sx = dirx>0?+1:-1（dirx==0 时向左探，同原版） */
  const bool vOK = yp ? fD : fU;
  float effX, effY;
  if (!hOK && vOK)       { effY = outY + outX; effX = 0.f; }        /* 水平撞墙→转垂直滑 */
  else if (hOK && !vOK)  { effX = outX + outY; effY = 0.f; }        /* 垂直撞墙→转水平滑 */
  else if (!hOK && !vOK) { cornerD[x] = outX + outY; effX = 0.f; effY = 0.f; } /* 死角全留源 */
  else                   { effX = outX; effY = outY; }
  sgnXD[x] = xp ? effX : -effX;
  vertD[x] = yp ? effY : -effY;
}

/* ---- 舞台 3：预计算（occF 慢化 + kSteer 横向转向 + 通量钳制 + 墙滑分派 → SoA 行缓冲） ---- */
static void preRow(const float* occupancy, const float* __restrict rhoA_c, const float* __restrict rhoS_m,
                   const float* __restrict rhoS_c, const float* __restrict rhoS_p,
                   const float* __restrict dirX, const float* __restrict dirY,
                   const float* __restrict cost, const uint8_t* __restrict flags,
                   float* __restrict stayD, float* __restrict cornerD,
                   float* __restrict sgnXD, float* __restrict vertD,
                   int W, int c, int H, float kSteer, float occCoef, float ft) {
  const bool yOK = (c > 0 && c + 1 < H);
  const __m256 v05 = _mm256_set1_ps(0.5f), v075 = _mm256_set1_ps(0.75f);
  const __m256 v10 = _mm256_set1_ps(1.0f), v025 = _mm256_set1_ps(0.25f);
  const __m256 v0625 = _mm256_set1_ps(0.0625f), vft = _mm256_set1_ps(ft);
  const __m256 vkS = _mm256_set1_ps(kSteer), vOC = _mm256_set1_ps(occCoef);
  const __m256 v40 = _mm256_set1_ps(4.0f), v1em6 = _mm256_set1_ps(1e-6f), v1e9 = _mm256_set1_ps(1e-9f);
  const __m256 vzero = _mm256_setzero_ps();
  const __m256 vgateRow = yOK ? _mm256_castsi256_ps(_mm256_set1_epi32(-1)) : _mm256_setzero_ps();
  const __m256 fabsM = _mm256_set1_ps(-0.0f);
  const __m256i izero = _mm256_setzero_si256();
  const __m256i i1 = _mm256_set1_epi32(1), i2 = _mm256_set1_epi32(2);
  const __m256i i4 = _mm256_set1_epi32(4), i8 = _mm256_set1_epi32(8), iones = _mm256_set1_epi32(-1);
  int x = 1;
  for (; x + 8 <= W - 1; x += 8) {
    const __m256 vr = _mm256_loadu_ps(rhoA_c + x);
    const __m256 vrS = _mm256_loadu_ps(occupancy + x);
    const __m256 vdx0 = _mm256_loadu_ps(dirX + x);
    const __m256 vdy0 = _mm256_loadu_ps(dirY + x);
    const __m256 vc = _mm256_loadu_ps(cost + x);
    /* occF 链（无收缩，逐位同构） */
    __m256 vt = _mm256_mul_ps(_mm256_mul_ps(v05, vrS), vOC);
    vt = _mm256_min_ps(v075, vt);
    vt = _mm256_sub_ps(v10, vt);
    vt = _mm256_max_ps(v025, vt);
    vt = _mm256_mul_ps(v0625, vt);
    const __m256 vsp = _mm256_mul_ps(vt, vft);
    /* 横向转向（cost>=4 门 + 行内 y 门；向量块覆盖 [1,W-2] 故 x 门恒真） */
    const __m256 mGate = _mm256_and_ps(_mm256_cmp_ps(vc, v40, _CMP_GE_OQ), vgateRow);
    const __m256 gXraw = _mm256_sub_ps(_mm256_loadu_ps(rhoS_c + x + 1), _mm256_loadu_ps(rhoS_c + x - 1));
    const __m256 gYraw = _mm256_sub_ps(_mm256_loadu_ps(rhoS_p + x), _mm256_loadu_ps(rhoS_m + x));
    const __m256 vgX = _mm256_mul_ps(gXraw, v05);
    const __m256 vgY = _mm256_mul_ps(gYraw, v05);
    /* 原版收缩镜像：latG = -(gX·diry) + gY·dirx */
    const __m256 vlatG = _mm256_fnmadd_ps(vgX, vdy0, _mm256_mul_ps(vgY, vdx0));
    const __m256 vt2 = _mm256_mul_ps(vkS, vlatG);
    const __m256 vbx = _mm256_fmadd_ps(vt2, vdy0, vdx0);
    const __m256 vby = _mm256_fnmadd_ps(vt2, vdx0, vdy0);
    const __m256 vbl = _mm256_sqrt_ps(_mm256_fmadd_ps(vbx, vbx, _mm256_mul_ps(vby, vby)));
    const __m256 mBend = _mm256_cmp_ps(vbl, v1em6, _CMP_GT_OQ);
    const __m256 vndx = _mm256_div_ps(vbx, vbl);
    const __m256 vndy = _mm256_div_ps(vby, vbl);
    const __m256 vdx1 = _mm256_blendv_ps(vdx0, vndx, mBend);
    const __m256 vdy1 = _mm256_blendv_ps(vdy0, vndy, mBend);
    const __m256 vdirx = _mm256_blendv_ps(vdx0, vdx1, mGate);
    const __m256 vdiry = _mm256_blendv_ps(vdy0, vdy1, mGate);
    /* 通量 + 源格可用量钳制（k=r/total 仅在选中道生效，未选中道的 inf/NaN 被 blend 丢弃） */
    const __m256 vfx = _mm256_mul_ps(_mm256_mul_ps(_mm256_andnot_ps(fabsM, vdirx), vsp), vr);
    const __m256 vfy = _mm256_mul_ps(_mm256_mul_ps(_mm256_andnot_ps(fabsM, vdiry), vsp), vr);
    const __m256 vtotal = _mm256_add_ps(vfx, vfy);
    const __m256 mClamp = _mm256_cmp_ps(vtotal, vr, _CMP_GT_OS);
    const __m256 vk = _mm256_div_ps(vr, vtotal);
    const __m256 voutX = _mm256_blendv_ps(vfx, _mm256_mul_ps(vfx, vk), mClamp);
    const __m256 voutY = _mm256_blendv_ps(vfy, _mm256_mul_ps(vfy, vk), mClamp);
    const __m256 vstay = _mm256_sub_ps(_mm256_sub_ps(vr, voutX), voutY);
    const __m256 mAct = _mm256_cmp_ps(vr, v1e9, _CMP_GT_OS);
    /* 开邻位掩码（静态预烘焙）：L=bit0 R=bit1 U=bit2 D=bit3 */
    const __m256i vfl = _mm256_cvtepu8_epi32(_mm_loadl_epi64((const __m128i*)(flags + x)));
    const __m256i mL = _mm256_cmpgt_epi32(_mm256_and_si256(vfl, i1), izero);
    const __m256i mR = _mm256_cmpgt_epi32(_mm256_and_si256(vfl, i2), izero);
    const __m256i mU = _mm256_cmpgt_epi32(_mm256_and_si256(vfl, i4), izero);
    const __m256i mD = _mm256_cmpgt_epi32(_mm256_and_si256(vfl, i8), izero);
    const __m256i mXp = _mm256_castps_si256(_mm256_cmp_ps(vdirx, vzero, _CMP_GT_OS));
    const __m256i mYp = _mm256_castps_si256(_mm256_cmp_ps(vdiry, vzero, _CMP_GT_OS));
    const __m256i mH = _mm256_or_si256(_mm256_and_si256(mXp, mR), _mm256_andnot_si256(mXp, mL));
    const __m256i mV = _mm256_or_si256(_mm256_and_si256(mYp, mD), _mm256_andnot_si256(mYp, mU));
    /* 墙滑分派（v0.4 语义）：effX/effY/corner 三路 blend，sumXY=outX+outY 三处共用（加法交换律逐位同值）。
     * innerX/innerY 为「该方向可走时」的出流：innerX = vOK?outX:sumXY（垂直撞墙才折水平），
     * innerY = hOK?outY:sumXY（水平撞墙才折垂直）——blendv(a,b,m)=m?b:a，两路操作数序互为镜像，
     * 勿再转置（v04 simd 首版曾把 innerX 写成 blendv(outX,sum,mV)=vOK?sum:outX，
     * 导致常态格 effX=outX+outY 多交付一份 outY，即每 tick +2.3% 质量泄漏）。 */
    const __m256 vsumXY = _mm256_add_ps(voutX, voutY);
    const __m256 vinnerX = _mm256_blendv_ps(vsumXY, voutX, _mm256_castsi256_ps(mV));
    const __m256 veffX = _mm256_blendv_ps(vzero, vinnerX, _mm256_castsi256_ps(mH));
    const __m256 vinnerY = _mm256_blendv_ps(vsumXY, voutY, _mm256_castsi256_ps(mH));
    const __m256 veffY = _mm256_blendv_ps(vzero, vinnerY, _mm256_castsi256_ps(mV));
    const __m256i mCor = _mm256_andnot_si256(mH, _mm256_andnot_si256(mV, iones));
    const __m256 vcorner = _mm256_blendv_ps(vzero, vsumXY, _mm256_castsi256_ps(mCor));
    /* 小于通量阈值的正质量留在源格，不能每帧丢弃稀薄尾部。 */
    __m256 vsgnX = _mm256_blendv_ps(_mm256_sub_ps(vzero, veffX), veffX, _mm256_castsi256_ps(mXp));
    vsgnX = _mm256_blendv_ps(vzero, vsgnX, mAct);
    __m256 vvert = _mm256_blendv_ps(_mm256_sub_ps(vzero, veffY), veffY, _mm256_castsi256_ps(mYp));
    vvert = _mm256_blendv_ps(vzero, vvert, mAct);
    _mm256_storeu_ps(stayD + x, _mm256_blendv_ps(vr, vstay, mAct));
    _mm256_storeu_ps(cornerD + x, _mm256_blendv_ps(vzero, vcorner, mAct));
    _mm256_storeu_ps(sgnXD + x, vsgnX);
    _mm256_storeu_ps(vertD + x, vvert);
  }
  preCellScalar(0, occupancy, rhoA_c, rhoS_m, rhoS_c, rhoS_p, dirX, dirY, cost, flags,
                stayD, cornerD, sgnXD, vertD, W, c, H, kSteer, occCoef, ft);
  for (; x < W; x++)
    preCellScalar(x, occupancy, rhoA_c, rhoS_m, rhoS_c, rhoS_p, dirX, dirY, cost, flags,
                  stayD, cornerD, sgnXD, vertD, W, c, H, kSteer, occCoef, ft);
}

/* ---- 舞台 4：拉式交付（hL → stay → corner → hR → vA → vB，原版累加序逐字复刻） ---- */
static void pullRow(float* __restrict dstRow, const float* __restrict stay,
                    const float* __restrict corner, const float* __restrict sgnX,
                    const float* __restrict vertA, const float* __restrict vertB, int W) {
  const __m256 vzero = _mm256_setzero_ps();
  int x = 1;
  for (; x + 8 <= W - 1; x += 8) {
    __m256 acc = _mm256_max_ps(_mm256_loadu_ps(sgnX + x - 1), vzero);               /* hL */
    acc = _mm256_add_ps(acc, _mm256_loadu_ps(stay + x));
    acc = _mm256_add_ps(acc, _mm256_loadu_ps(corner + x));
    acc = _mm256_add_ps(acc, _mm256_sub_ps(vzero,
             _mm256_min_ps(_mm256_loadu_ps(sgnX + x + 1), vzero)));                 /* hR */
    acc = _mm256_add_ps(acc, _mm256_max_ps(_mm256_loadu_ps(vertA + x), vzero));     /* vA */
    acc = _mm256_add_ps(acc, _mm256_sub_ps(vzero,
             _mm256_min_ps(_mm256_loadu_ps(vertB + x), vzero)));                    /* vB */
    _mm256_storeu_ps(dstRow + x, acc);
  }
  auto cell = [&](int xx) {
    float acc = 0.f;
    if (xx > 0) { const float s = sgnX[xx - 1]; acc = (s > 0.f) ? s : 0.f; }        /* hL */
    acc += stay[xx];
    acc += corner[xx];
    if (xx + 1 < W) { const float s = sgnX[xx + 1]; acc += (s < 0.f) ? -s : 0.f; } /* hR */
    { const float s = vertA[xx]; acc += (s > 0.f) ? s : 0.f; }                      /* vA */
    { const float s = vertB[xx]; acc += (s < 0.f) ? -s : 0.f; }                     /* vB */
    dstRow[xx] = acc;
  };
  cell(0);
  for (; x < W; x++) cell(x);
}

/* ==================== SIMD 场引擎（对外接口与 v04 完全一致） ==================== */
struct FluidField {
  Sim* S; Field* F; int V, W, H;
  std::vector<float> rho, rhoNext;
  std::vector<uint8_t> flags;     /* 静态开邻位掩码：bit0=L bit1=R bit2=U bit3=D */
  std::vector<ThreadBuf> bufs;    /* 每线程流水线行缓冲池（懒分配，首触归线程） */
  std::vector<int> nearIndex, farIndex;
  double spawned = 0, arrived = 0;
  double stepMs = 0;
  float kSteer = 1.5f;
  float occCoef = 0.10f;
  float aheadWeight = .65f;
  std::unique_ptr<cfx_cpu::MassGrid> volumes;
  std::vector<uint32_t> spawnRegions;
  uint32_t spawnArea = 0;

  FluidField(Sim* s, int side = 0) : S(s), F(&s->fields[0]), V(s->w * s->h), W(s->w), H(s->h) {
    if (side) {
      buildVolumes(side, [](int v) { return v; });
      return;
    }
    rho.assign(V,0.f); rhoNext.assign(V,0.f); flags.assign(V,0);
    bakeFlags(0, 0, W - 1, H - 1);
    // Only the four 2k scenarios have calibrated arrival curves for v0.7.
    if (W == 96 && H == 54) bakeLookahead();
  }

  // v0.7: store downstream addresses in the five-row ring. Field directions
  // can change far from the edited brush, so rebuild these on every new field.
  void bakeLookahead() {
    nearIndex.resize(V); farIndex.resize(V);
    auto offset = [](float d) { return (d > .57f) - (d < -.57f); };
    for (int v = 0; v < V; ++v) {
      int x = v%W, y = v/W, dx = offset(F->dirX[v]), dy = offset(F->dirY[v]);
      auto downstream = [&](int distance, int fallback) {
        int u = x + distance*dx, w = y + distance*dy;
        return S->inb(u,w) && !S->blocked[w*W+u] ? (w%5)*W+u : fallback;
      };
      nearIndex[v] = downstream(1,(y%5)*W+x);
      farIndex[v] = downstream(2,nearIndex[v]);
    }
  }

  const float* occupancyRow(ThreadBuf& tb, int y) const {
    const float* center = tb.rhoSRow(y);
    if (nearIndex.empty() || aheadWeight == 0) return center;
    const float a = aheadWeight*(2.f/3.f);
    const float* smoothed = tb.rhoS.data();
    const int* d1 = nearIndex.data()+y*W;
    const int* d2 = farIndex.data()+y*W;
    #pragma omp simd
    for (int x = 0; x < W; ++x)
      tb.ahead[x] = (1.f-aheadWeight)*center[x] + a*(smoothed[d1[x]] + .5f*smoothed[d2[x]]);
    return tb.ahead.data();
  }

  void bakeFlags(int x0, int y0, int x1, int y1) {
    for (int y = std::max(0,y0); y <= std::min(H-1,y1); y++)
    for (int x = std::max(0,x0); x <= std::min(W-1,x1); x++) {
      const int v = y * W + x;
      const bool L = (x > 0 && !S->blocked[v - 1]);
      const bool R = (x + 1 < W && !S->blocked[v + 1]);
      const bool U = (y > 0 && !S->blocked[v - W]);
      const bool D = (y + 1 < H && !S->blocked[v + W]);
      flags[v] = (uint8_t)((L ? 1 : 0) | (R ? 2 : 0) | (U ? 4 : 0) | (D ? 8 : 0));
    }
  }

  bool spawnCell(int v) const {
    const int x=v%W, y=v/W, dx=x-F->gx, dy=y-F->gy;
    return x>=2 && x<W-2 && y>=1 && y<H-1 && !S->blocked[v] &&
           F->dist[v]<IINF && F->dist[v]>=(W>1000 ? 80 : 15)*SCALE &&
           dx*dx+dy*dy >= (W>1000 ? 150*150 : 10*10);
  }

  template<class Move>
  void buildVolumes(int side, Move remap) {
    auto updated=std::make_unique<cfx_cpu::MassGrid>();
    updated->build(W,H,side,float(SCALE),
      [&](int v){ return S->blocked[v]!=0; },
      [&](int v){ return F->dist[v]<IINF ? uint32_t(F->dist[v]) : cfx_cpu::unreachable; },
      [&](int v){ return spawnCell(v); },true,W>1000 ? .16 : 0.,.011/side);
    // Coarse volumes spread a queue over more cells. Compensate using
    // an effective drag for each of the two large demonstration maps.
    updated->congestion(W>1000 ? .165 : .17, 0.);
    if (volumes && spawned>0) {
      for (int v=0; v<V; ++v) {
        const double amount=volumes->density(v);
        if (amount>0) updated->transfer(updated->owner(remap(v)),amount,volumes->waitingDensity(v));
      }
      updated->restoreTotals(spawned,arrived);
    }
    spawnRegions.clear();
    spawnArea=0;
    for (uint32_t id=0;id<updated->regions();++id) if (spawnCell(updated->firstCell(id))) {
      spawnRegions.push_back(id);
      spawnArea+=updated->area(id);
    }
    volumes=std::move(updated);
  }

  bool inject(double mass) {
    if (volumes) {
      if (!spawnArea) return false;
      const double per=mass/spawnArea;
      for (auto id:spawnRegions) volumes->add(id,per*volumes->area(id));
      spawned+=mass;
      volumes->restoreTotals(spawned,arrived);
      return true;
    }
    const float gx = (float)F->gx, gy = (float)F->gy;
    const float minDSq = (W > 1000) ? 150.f * 150.f : 10.f * 10.f;
    const float minCost = (W > 1000) ? 80.f : 15.f;
    auto eligible = [&](int x, int y) {
      const int v = y * W + x;
      const float dx = (float)x - gx, dy = (float)y - gy;
      return !S->blocked[v] && F->dist[v] < IINF && F->cost[v] >= minCost &&
             dx * dx + dy * dy >= minDSq;
    };
    int count = 0;
    #pragma omp parallel for reduction(+:count) if(V > 65536)
    for (int y = 1; y < H - 1; y++) for (int x = 2; x < W - 2; x++)
      count += eligible(x,y);
    if (!count) return false;
    const float per = (float)(mass / count);
    #pragma omp parallel for if(V > 65536)
    for (int y = 1; y < H - 1; y++) for (int x = 2; x < W - 2; x++)
      if (eligible(x,y)) rho[y * W + x] += per;
    spawned += mass;
    return true;
  }

  double totalMass() const {
    if (volumes) return volumes->remaining();
    double m = 0; for (float r : rho) m += r; return m;
  }

  void step(float ft) {
    if (volumes) {
      // A single free-flow factor for the winding mega30x map across loads.
      // Ultra uses its own wall-queue model. SDK callers set their own speed.
      volumes->step(.0625*(W>1000 ? ft : .935f*ft));
      arrived=volumes->arrived();
      return;
    }
    auto t0 = std::chrono::steady_clock::now();
    const float gx = F->gx + 0.5f, gy = F->gy + 0.5f;
    const float goalRho = rho[F->gy * W + F->gx];
    const float rad = 1.20f + std::min(2.50f, goalRho * 0.08f);
    const float rad2 = rad * rad;
    double absArr = 0;
    const float* rhoP = rho.data();
    const float* costP = F->cost.data();
    const float* dirXP = F->dirX.data();
    const float* dirYP = F->dirY.data();
    const uint8_t* flagsP = flags.data();
    float* rhoNextP = rhoNext.data();
    const int maxThreads=omp_get_max_threads();
    if (bufs.size() < (size_t)maxThreads) bufs.resize(maxThreads);
    auto stripe=[&](int nt,int tid) {
      const int y0 = (int)((long long)H * tid / nt);
      const int y1 = (int)((long long)H * (tid + 1) / nt);
      ThreadBuf& tb = bufs[(size_t)tid];
      tb.init(W);
      double locArr = 0;
      /* pre(p±1) 需要平滑行 p±3 及吸收行 p±4。只对本线程负责的行计吸收量。 */
      for (int p = y0 - 8; p < y1; p++) {
        const int a = p + 4;
        if (a >= 0 && a < H) {
          const double rowAbs = absorbRow(rhoP + (size_t)a * W, costP + (size_t)a * W,
                                          tb.rhoARow(a), W, a, gx, gy, rad2);
          if (a >= y0 && a < y1) locArr += rowAbs;   /* 吸收只由带主计数（halo 行不计） */
        }
        const int s = p + 3;
        if (s >= std::max(0,y0-3) && s < H) {
          const int r0 = s > 0 ? s - 1 : 0, r2 = s + 1 < H ? s + 1 : H - 1;
          smoothRow(tb.rhoARow(r0), tb.rhoARow(s), tb.rhoARow(r2), tb.rhoSRow(s), W);
        }
        const int c = p + 1;
        if (c >= std::max(0,y0-1) && c < H) {
          const int m1 = c > 0 ? c - 1 : 0, p1 = c + 1 < H ? c + 1 : H - 1;
          preRow(occupancyRow(tb,c), tb.rhoARow(c), tb.rhoSRow(m1), tb.rhoSRow(c), tb.rhoSRow(p1),
                 dirXP + (size_t)c * W, dirYP + (size_t)c * W, costP + (size_t)c * W,
                 flagsP + (size_t)c * W,
                 tb.preRow(c, 0), tb.preRow(c, 1), tb.preRow(c, 2), tb.preRow(c, 3),
                 W, c, H, kSteer, occCoef, ft);
        }
        if (p >= y0) {
          const float* vertA = (p > 0) ? (const float*)tb.preRow(p - 1, 3) : tb.zeroRow();
          const float* vertB = (p + 1 < H) ? (const float*)tb.preRow(p + 1, 3) : tb.zeroRow();
          pullRow(rhoNextP + (size_t)p * W, tb.preRow(p, 0), tb.preRow(p, 1), tb.preRow(p, 2),
                  vertA, vertB, W);
        }
      }
      return locArr;
    };
    if (maxThreads==1) absArr=stripe(1,0);
    else {
      #pragma omp parallel reduction(+:absArr)
      {
        absArr+=stripe(omp_get_num_threads(),omp_get_thread_num());
      }
    }
    arrived += absArr;
    std::swap(rho, rhoNext);
    stepMs += std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - t0).count();
  }
};

/* ---------- 网页预览：固定分块、按质量分配配额、块内等质量间隔采样 ---------- */
struct MatPoint { float x, y; };
static_assert(sizeof(MatPoint) == 2 * sizeof(float), "SSE expects packed float pairs");
static inline uint32_t matHash(uint32_t a, uint32_t b, uint32_t c) {
  uint32_t h = a * 0x9E3779B1u ^ b * 0x85EBCA77u ^ c * 0xC2B2AE3Du;
  h ^= h >> 15; h *= 0x2545F491u; h ^= h >> 13;
  return h;
}
static double phase(uint32_t h) { return ((h & 65535u) + .5) / 65536.; }

template<class Body>
static void previewBlocks(int blocks,const Body& body) {
  if (blocks<16 || omp_get_max_threads()==1) {
    for (int b=0;b<blocks;++b) body(b);
  } else {
    #pragma omp parallel for schedule(static)
    for (int b=0;b<blocks;++b) body(b);
  }
}

// 固定块边界和加法顺序，不依赖 OpenMP 实际线程数。只构造要显示的点。
// 每个块的配额由累计质量取整之差决定，块内用独立的固定种子打散采样相位。
static double materialize(const std::vector<float>& rho, int V, int W, int /*H*/,
                          std::vector<MatPoint>& out, uint32_t seed, int cap = 130000) {
  constexpr int block = 2048;
  const int blocks = (V + block - 1) / block;
  struct Range { double mass; int start; };
  thread_local std::vector<Range> ranges;
  ranges.resize(blocks + 1);
  auto* r = ranges.data();  // OpenMP 工作线程共享调用方的缓存
  previewBlocks(blocks,[&](int b) {
    int v = b * block, end = std::min(V, v + block);
    __m256d sum = _mm256_setzero_pd();
    for (; v + 4 <= end; v += 4)
      sum = _mm256_add_pd(sum, _mm256_cvtps_pd(_mm_loadu_ps(rho.data() + v)));
    double a[4]; _mm256_storeu_pd(a, sum);
    double m = (a[0] + a[1]) + (a[2] + a[3]);
    for (; v < end; ++v) m += rho[v];
    r[b].mass = m;
  });
  double mass = 0;
  for (int b = 0; b < blocks; ++b) mass += r[b].mass;
  const int n = int(std::min(double(cap), mass + .5));
  out.resize(n);
  if (!n) return mass;
  const double offset = phase(matHash(seed, 1, 0)), scale = n / mass;
  double prefix = 0;
  for (int b = 0; b < blocks; ++b) {
    r[b].start = int(prefix * scale + offset);
    prefix += r[b].mass;
  }
  r[blocks].start = n;
  previewBlocks(blocks,[&](int b) {
    int dst = r[b].start, limit = r[b+1].start;
    if (dst == limit) return;
    const double spacing = r[b].mass / (limit - dst);
    double target = spacing * phase(matHash(b, 2, seed)), acc = 0;
    const int end = std::min(V, (b+1)*block);
    for (int v = b*block; v < end && dst < limit; ++v) {
      acc += rho[v];
      if (acc <= target) continue;
      int count = 1;
      target += spacing;
      while (target < acc && dst + count < limit) { ++count; target += spacing; }
      const int cols = count == 1 ? 1 : int(std::ceil(std::sqrt(double(count))));
      const float pitch = 1.f / cols;
      const int x = v % W, y = v / W;
      for (int i = 0; i < count; ++i) {
        const uint32_t h = matHash(v, i, seed);
        const float jx = float(phase(h) - .5) * .06f, jy = float(phase(h >> 16) - .5) * .06f;
        out[dst++] = {x + (i % cols + .5f + jx)*pitch, y + (i / cols + .5f + jy)*pitch};
      }
    }
  });
  return mass;
}

using Timer = std::chrono::steady_clock;
static double preview(const FluidField& f,std::vector<MatPoint>& points) {
  if (!f.spawned) { points.clear(); return 0.; }
  if (!f.volumes) return materialize(f.rho,f.V,f.W,f.H,points,777u);
  const double alive=f.volumes->remaining();
  points.resize(size_t(std::min(130000.,alive+.5)));
  points.resize(f.volumes->sample(points.data(),uint32_t(points.size())));
  return alive;
}

struct ServerState {
  std::unique_ptr<Sim, decltype(&cfx_destroy)> S{nullptr, cfx_destroy};
  std::unique_ptr<FluidField> ff;
  std::string scen;
  bool paused = false, uncapped = false;
  bool useVolumes = false;
  double speed = 1, carry = 0, stepMs = 0, simFps = 0;
  int64_t tick = 0, fpsTicks = 0;
  Timer::time_point fpsStart;
  int mapVer = 0;
  uint64_t revision = 0;
  std::mutex mu;

  void resetRate() {
    fpsStart = Timer::now();
    fpsTicks = 0; simFps = 0; carry = 0;
  }
} g;

static bool supported(const std::string& s) {
  return s == "ultra600x" || s == "mega30x" || s == "rooms2k" ||
         s == "maze2k" || s == "open2k" || s == "extreme2k";
}
static int defaultMass(const std::string& s) {
  return s == "ultra600x" ? 1000000 : s == "mega30x" ? 50000 : 2000;
}
static void buildScenario(const std::string& name, double mass) {
  g.ff.reset();
  g.S.reset(static_cast<Sim*>(cfx_create(96,54)));
  cfx_seed(g.S.get(), 777);
  cfx_set_flag(g.S.get(), "corr", 0);
  const bool ultra = name=="ultra600x";
  const int side = g.useVolumes ? (ultra ? 32 : name=="mega30x" ? 12 : 0) : 0;
  if (side) {
    // Use the same seeded generator and clearance-weighted distance grid.
    // No second route solve, per-agent grid or transient dummy actors.
    Sim& s=*g.S;
    s.w=ultra ? 2560 : 576; s.h=ultra ? 1440 : 324; s.V=s.w*s.h;
    s.blocked.resize(s.V); s.clearance.resize(s.V); s.wallMask.resize(s.V);
    auto& field=s.fields[0];
    field.dist.resize(s.V);
    if (ultra) genUltra600xMap(s); else genMegaMultiObstacles(s);
    dialSolve(s,field,s.id(field.gx,field.gy));
  } else {
    cfx_scenario(g.S.get(), name.c_str());
    cfx_clear_agents(g.S.get());
  }
  g.ff = std::make_unique<FluidField>(g.S.get(),side);
  g.ff->kSteer = .4f;
  g.ff->occCoef = g.ff->nearIndex.empty() ? .15f : .18f;
  g.ff->inject(mass);
  g.scen = name;
  g.tick = 0; g.stepMs = 0; ++g.mapVer;
  g.resetRate();
}

// 仅在笔刷范围内沿原有通路做多源 BFS。质量移至最近的未覆盖开格，
// 不穿越旧墙。若笔刷完全覆盖了一个有质量的孤岛，拒绝整次编辑。
static bool editWall(int x, int y, int radius, bool blocked) {
  Sim& s = *g.S;
  FluidField& f = *g.ff;
  if (!s.inb(x,y) || radius < 1 || radius > 64) return false;
  const int dx = x-f.F->gx, dy = y-f.F->gy;
  if (blocked && dx*dx + dy*dy <= radius*radius) return false;
  const int left = x-radius-1, top = y-radius-1, side = radius*2+3;
  auto key = [&](int v) { return (v/s.w-top)*side + v%s.w-left; };
  std::vector<int> cells, target(side*side, -1), queue;
  for (int j = -radius; j <= radius; ++j) for (int i = -radius; i <= radius; ++i) {
    if (i*i + j*j > radius*radius || !s.inb(x+i,y+j)) continue;
    int v = s.id(x+i, y+j);
    if (s.blocked[v] == blocked) continue;
    cells.push_back(v);
    target[key(v)] = -2;
  }
  if (cells.empty()) return true;
  if (blocked) {
    auto neighbors = [&](int v, auto visit) {
      if (v%s.w) visit(v-1);
      if (v%s.w+1 < s.w) visit(v+1);
      if (v >= s.w) visit(v-s.w);
      if (v+s.w < s.V) visit(v+s.w);
    };
    for (int v : cells) neighbors(v, [&](int u) {
      if (target[key(v)] == -2 && target[key(u)] == -1 && !s.blocked[u]) {
        target[key(v)] = u;
        queue.push_back(v);
      }
    });
    for (size_t i = 0; i < queue.size(); ++i) {
      int v = queue[i];
      neighbors(v, [&](int u) {
        if (target[key(u)] == -2) {
          target[key(u)] = target[key(v)];
          queue.push_back(u);
        }
      });
    }
    for (int v : cells)
      if (target[key(v)]<0 && (f.volumes ? f.volumes->density(v) : f.rho[v])>0) return false;
    if (!f.volumes) for (int v : cells) if (f.rho[v] > 0) {
      f.rho[target[key(v)]] += f.rho[v];
      f.rho[v] = 0;
    }
  }
  for (int v : cells) s.blocked[v] = blocked;
  recountOpen(s);
  if (f.volumes) {
    dialSolve(s,*f.F,s.id(f.F->gx,f.F->gy));
    f.buildVolumes(f.volumes->side(),[&](int v) {
      return s.blocked[v] ? target[key(v)] : v;
    });
  } else {
    computeField(s, *f.F);
    f.bakeFlags(left, top, x+radius+1, y+radius+1);
    if (!f.nearIndex.empty()) f.bakeLookahead();
  }
  ++g.mapVer;
  return true;
}

#ifndef FLUID_NO_MAIN
#include "fluid_http.h"

#include "fluid_base64.h"

struct Frame {
  uint64_t revision;
  int mapVer;
  bool volumes;
  std::shared_ptr<const std::string> map, dictionary;
  std::string body, packed;
  bool has(bool compact) const {
    return compact && volumes ? !packed.empty() : !body.empty();
  }
};

// The last owner returns a frame only after the socket has finished reading
// it. Retain a bounded number of large buffers across ticks. A stalled client
// can pin its own frame but cannot prevent the next simulation publication.
struct FramePool {
  std::mutex mu;
  std::unique_ptr<Frame> idle[3];
  size_t count=0;
  std::shared_ptr<Frame> take() {
    std::unique_ptr<Frame> frame;
    {
      std::lock_guard<std::mutex> lock(mu);
      if (count) frame=std::move(idle[--count]);
    }
    if (!frame) frame=std::make_unique<Frame>();
    return {frame.release(),[this](Frame* p) {
      std::unique_ptr<Frame> retired(p);
      p->map.reset();
      p->dictionary.reset();
      std::lock_guard<std::mutex> lock(mu);
      if (count<std::size(idle)) idle[count++]=std::move(retired);
    }};
  }
} framePool;
struct Broadcast {
  std::atomic<int> clients{0}, compactClients{0};
  std::mutex mu;
  uint64_t minimum = 0;
  std::condition_variable published;
  std::shared_ptr<const Frame> latest;
} hub;

static void stream(Socket fd, bool compact) {
  if (!sendAll(fd, "HTTP/1.1 200 OK\r\nContent-Type: text/event-stream\r\n"
                   "Cache-Control: no-store\r\nConnection: keep-alive\r\n\r\n")) return;
  uint64_t last;
  auto& subscribers=compact ? hub.compactClients : hub.clients;
  {
    std::lock_guard<std::mutex> state(g.mu);
    ++subscribers;
    last = g.revision - 1; // never start with a stale frame from an idle hub
  }
  std::unique_lock<std::mutex> lock(hub.mu);
  int mapVer = 0;
  for (;;) {
    // Readers only hold the frame in flight. Never block simulation on a slow socket.
    bool ready = hub.published.wait_for(lock, std::chrono::seconds(5), [&] {
      return hub.latest && hub.latest->revision > last && hub.latest->revision >= hub.minimum &&
             hub.latest->has(compact);
    });
    auto frame = hub.latest;
    lock.unlock();
    bool ok;
    if (ready) {
      bool sendMap = mapVer != frame->mapVer;
      const bool packed = compact && frame->volumes;
      ok = sendAll(fd, packed ? frame->packed : frame->body) &&
           (!sendMap || sendAll(fd, *frame->map)) &&
           (!sendMap || !packed || sendAll(fd, *frame->dictionary)) &&
           sendAll(fd, "}\n\n");
      if (ok) { last = frame->revision; mapVer = frame->mapVer; }
    } else ok = sendAll(fd, ": keepalive\n\n");
    lock.lock();
    if (!ok) break;
  }
  --subscribers;
}

static const char* boolean(bool b) { return b ? "true" : "false"; }

// One immutable dictionary per topology. Every later frame can be decoded
// against it independently, even after a client skips intermediate frames.
static std::shared_ptr<const std::string> sampleDictionary(const cfx_cpu::MassGrid& grid) {
  std::vector<uint32_t> starts(grid.regions()+1);
  for (uint32_t i=0;i<grid.regions();++i) starts[i]=grid.sampleOffset(i);
  const auto& points=grid.sampleDictionary();
  starts.back()=uint32_t(points.size());
  auto encoded=std::make_shared<std::string>(",\"starts\":\"");
  append64(*encoded,starts.data(),starts.size()*sizeof(uint32_t));
  *encoded+="\",\"dictionary\":\"";
  append64(*encoded,points.data(),points.size()*sizeof(cfx_cpu::XY));
  *encoded+='"';
  return encoded;
}

static void publish(std::unique_lock<std::mutex>& lock, bool raw, bool compact) {
  static std::vector<MatPoint> points, extra;
  static std::vector<int32_t> runs;
  auto frame = framePool.take();
  frame->revision = g.revision;
  frame->mapVer = g.mapVer;
  std::vector<uint8_t> bitmap;
  if (hub.latest && g.mapVer == hub.latest->mapVer) {
    frame->map = hub.latest->map;
    frame->dictionary = hub.latest->dictionary;
  }
  else bitmap = g.S->blocked;
  const auto& f = *g.ff;
  frame->volumes=bool(f.volumes);
  if (!frame->volumes) { raw=true; compact=false; }
  auto start = Timer::now();
  double alive=0.;
  size_t sampleCount=0;
  uint32_t literals=0;
  if (compact) {
    constexpr uint32_t maxSamples=130000;
    alive=f.volumes->remaining();
    if (!frame->dictionary) frame->dictionary=sampleDictionary(*f.volumes);
    runs.resize(f.volumes->regions());
    extra.resize(maxSamples);
    // With both subscriber types, emit the legacy positions and compact
    // representation in one pass over exactly the same region quotas.
    if (raw) points.resize(size_t(std::min(double(maxSamples),alive+.5)));
    sampleCount=f.volumes->sampleRuns(runs.data(),extra.data(),maxSamples,literals,
                                      raw ? points.data() : nullptr);
    if (raw) points.resize(sampleCount);
  } else {
    alive=preview(f,points);
    sampleCount=points.size();
  }
  double previewMs = std::chrono::duration<double,std::milli>(Timer::now()-start).count();
  const double total = alive+f.arrived;
  char meta[1024];
  std::snprintf(meta, sizeof(meta),
    "data: {\"engine\":\"fluid\",\"mode\":\"flow\",\"t\":%lld,\"mapVer\":%d,"
    "\"gw\":%d,\"gh\":%d,\"speed\":%.6g,\"paused\":%s,\"uncapped\":%s,"
    "\"simFps\":%.2f,\"stepMs\":%.4f,\"previewMs\":%.4f,\"sampleCount\":%zu,"
    "\"solver\":\"%s\",\"volumeSide\":%d,\"regionCount\":%u,"
    "\"stats\":{\"scenario\":\"%s\",\"tick\":%lld,\"gx\":%d,\"gy\":%d,"
    "\"alive\":%lld,\"arrived\":%lld,\"mass\":%.12g,\"arrivedMass\":%.12g,\"spawned\":%.12g,"
    "\"csr\":%.5f,\"stretch\":null,\"corrN\":0,\"lost\":null,\"makespan\":null},\"pos\":\"",
    (long long)g.tick, g.mapVer, f.W, f.H, g.speed, boolean(g.paused), boolean(g.uncapped),
    g.simFps, g.stepMs, previewMs, sampleCount, f.volumes ? "volume" : "fine",
    f.volumes ? f.volumes->side() : 0, f.volumes ? f.volumes->regions() : 0u,
    g.scen.c_str(), (long long)g.tick,
    f.F->gx, f.F->gy, std::llround(alive), std::llround(f.arrived), alive, f.arrived, f.spawned,
    total > 0 ? 100.*f.arrived/total : 0.);
  lock.unlock();
  if (!frame->map) {
    auto map = std::make_shared<std::string>(",\"map\":\"");
    append64(*map, bitmap.data(), bitmap.size());
    *map += '"';
    frame->map = map;
  }
  const size_t prefix=std::strlen(meta);
  auto positions=[&](std::string& body,const MatPoint* pos,size_t n) {
    const size_t bytes=n*sizeof(MatPoint);
    // Retain the previous size until resize, avoiding a zero-fill pass.
    body.resize(prefix+(bytes+2)/3*4);
    std::memcpy(body.data(),meta,prefix);
    write64(body.data()+prefix,pos,bytes);
  };
  if (raw) {
    auto& body=frame->body;
    const size_t n=points.size();
    body.reserve(1200 + 12*n);
    positions(body,points.data(),n);
    body += "\",\"st\":\"";
    // All fluid preview points have state byte 0.
    body.append((n*8+5)/6, 'A');
    body.append((3-n%3)%3, '=');
    body += '"';
  } else frame->body.clear();
  if (compact) {
    auto& packed=frame->packed;
    packed.reserve(1200 + 12*literals + 6*runs.size());
    positions(packed,extra.data(),literals);
    packed += "\",\"encoding\":\"regions1\",\"runs\":\"";
    append64(packed,runs.data(),runs.size()*sizeof(int32_t));
    packed += '"';
  } else frame->packed.clear();
  const double packetMs=std::chrono::duration<double,std::milli>(Timer::now()-start).count();
  std::snprintf(meta,sizeof(meta),",\"packetMs\":%.4f",packetMs);
  if (raw) frame->body += meta;
  if (compact) frame->packed += meta;
  lock.lock();
  if (frame->revision == g.revision) {
    // Only the simulation thread replaces latest. Readers never take the
    // simulation lock while waiting for, or writing, subsequent frames.
    std::lock_guard<std::mutex> writer(hub.mu);
    hub.latest = std::move(frame);
    hub.published.notify_all();
  }
}

struct Result {
  const char* status;
  std::string body;
};
static Result invalid(const char* error) {
  return {"400 Bad Request", std::string("{\"ok\":false,\"error\":\"")+error+"\"}"};
}
static Result control(const std::string& path, const std::string& url) {
  std::lock_guard<std::mutex> lock(g.mu);
  std::string body = "{\"ok\":true";
  if (path == "/api/scenario") {
    auto name = query(url,"name");
    if (!supported(name)) return invalid("only single-field scenarios are supported");
    buildScenario(name, defaultMass(name));
    body += ",\"agents\":" + std::to_string(std::llround(g.ff->totalMass()));
  } else if (path == "/api/mode") {
    if (query(url,"m") != "flow") return invalid("fluid supports flow only");
  } else if (path == "/api/inject") {
    int n = 500;
    if (!number(query(url,"n","500"), n, 1, 1000000))
      return invalid("n must be an integer from 1 to 1000000");
    if (g.ff->spawned + n > 100000000) return invalid("clear before injecting more mass");
    const bool empty = g.ff->spawned == 0;
    if (!g.ff->inject(n)) return invalid("no reachable spawn cells");
    if (empty) g.resetRate();
    body += ",\"agents\":" + std::to_string(std::llround(g.ff->totalMass()));
  } else if (path == "/api/clear") {
    std::fill(g.ff->rho.begin(), g.ff->rho.end(), 0.f);
    if (g.ff->volumes) g.ff->volumes->clear();
    g.ff->spawned = g.ff->arrived = 0;
    g.resetRate();
    g.stepMs = 0;
  } else if (path == "/api/pause") {
    g.paused = !g.paused;
    g.resetRate();
    body += std::string(",\"paused\":") + boolean(g.paused);
  } else if (path == "/api/speed") {
    double x;
    if (!number(query(url,"x"), x, .25, 32.)) return invalid("invalid speed");
    g.speed = x;
    g.resetRate();
    body += ",\"speed\":" + std::to_string(x);
  } else if (path == "/api/uncapped") {
    g.uncapped = !g.uncapped;
    g.resetRate();
    body += std::string(",\"uncapped\":") + boolean(g.uncapped);
  } else if (path == "/api/wall") {
    int x, y, r = 1, b;
    if (!number(query(url,"x"), x, 0, g.S->w-1) || !number(query(url,"y"), y, 0, g.S->h-1) ||
        !number(query(url,"b"), b, 0, 1) ||
        !number(query(url,"r","1"), r, 1, 64))
      return invalid("invalid brush");
    if (!editWall(x,y,r,b)) return invalid("brush would cover the goal or trap mass");
  } else return {"404 Not Found", "{\"ok\":false,\"error\":\"unknown route\"}"};
  {
    std::lock_guard<std::mutex> writer(hub.mu);
    hub.minimum = ++g.revision;
  }
  return {"200 OK", body+"}"};
}

static std::string ui;
static int maxThreads;
static void handle(Socket fd) {
  std::string method, url;
  if (!configureSocket(fd) || !readRequest(fd, method, url)) return;
  auto path = url.substr(0, url.find('?'));
  if (method == "GET" && path == "/stream") return stream(fd,query(url,"format")=="regions1");
  if (method == "GET" && path == "/") return respond(fd, ui, "200 OK", "text/html; charset=utf-8");
  if (method != "GET" && method != "POST")
    return respond(fd, "{\"ok\":false}", "405 Method Not Allowed");
  omp_set_num_threads(maxThreads);
  auto result = control(path, url);
  respond(fd, result.body, result.status);
}
static void acceptLoop(Socket listener) {
  static std::atomic<int> active{0};
  for (;;) {
    Socket fd = accept(listener, nullptr, nullptr);
    if (fd == invalidSocket) {
      if (!interrupted()) std::this_thread::sleep_for(std::chrono::milliseconds(10));
      continue;
    }
    if (active >= 48) { closeSocket(fd); continue; }
    ++active;
    try {
      std::thread([fd] {
        handle(fd);
        closeSocket(fd);
        --active;
      }).detach();
    } catch (const std::system_error&) {
      closeSocket(fd);
      --active;
    }
  }
}

static void advance() {
  if (g.paused || g.ff->spawned == 0) return;
  auto start = Timer::now();
  int steps = 64;
  if (!g.uncapped) {
    g.carry += g.speed;
    steps = int(g.carry);
    g.carry -= steps;
  }
  int done = 0;
  while (done < steps) {
    g.ff->step(1.f);
    ++done;
    if (Timer::now()-start >= std::chrono::milliseconds(g.uncapped ? 14 : 80)) break;
  }
  auto end = Timer::now();
  if (done) {
    g.stepMs = std::chrono::duration<double,std::milli>(end-start).count()/done;
    g.tick += done;
    g.fpsTicks += done;
    ++g.revision;
  }
  const double seconds = std::chrono::duration<double>(end-g.fpsStart).count();
  if (seconds >= .5) {
    g.simFps = g.fpsTicks / seconds;
    g.fpsTicks = 0;
    g.fpsStart = end;
  }
}

int main(int argc, char** argv) {
  int port = 8940;
  const std::string name = argc > 2 ? argv[2] : "ultra600x";
  const std::string solver = argc>3 ? argv[3] : "fine";
  if (argc > 4 || (argc > 1 && !number(argv[1], port, 1, 65535)) || !supported(name) ||
      (solver!="fine" && solver!="volume")) {
    std::fprintf(stderr, "usage: fluid_serve [port [single-field-scenario [fine|volume]]]\n");
    return 2;
  }
  g.useVolumes=solver=="volume";
  ui = loadUI(argv[0]);
  if (ui.empty()) { std::fprintf(stderr, "Cannot locate pathfinder/native/ui.html\n"); return 1; }
  Socket listener = listenLocal(port);
  if (listener == invalidSocket) { std::fprintf(stderr, "Cannot listen on 127.0.0.1:%d\n", port); return 1; }
  maxThreads = omp_get_max_threads();
  if (!std::getenv("OMP_NUM_THREADS")) maxThreads = std::min(6, maxThreads);
  omp_set_num_threads(maxThreads);
  buildScenario(name, defaultMass(name));
  ++g.revision;
  std::printf("CFX-Nav fluid | http://127.0.0.1:%d/ | %s | %.0f mass | %s\n",
              port, name.c_str(), g.ff->spawned, g.ff->volumes ? "volume" : "fine");
  std::fflush(stdout);
  std::thread(acceptLoop, listener).detach();
  const auto period = std::chrono::nanoseconds(1000000000/60);
  auto deadline = Timer::now();
  for (;;) {
    std::unique_lock<std::mutex> lock(g.mu);
    // Thread dispatch dominates a 96x54 field, particularly with sleeping OpenMP teams.
    omp_set_num_threads(g.ff->V < 65536 ? 1 : maxThreads);
    advance();
    const bool raw=hub.clients>0, compact=hub.compactClients>0;
    // A new format may subscribe while paused. Publish it for the same
    // revision without causing existing readers to redraw the idle scene.
    if ((raw || compact) && (!hub.latest || hub.latest->revision != g.revision ||
        (raw && !hub.latest->has(false)) || (compact && !hub.latest->has(true))))
      publish(lock,raw,compact);
    lock.unlock();
    deadline = std::max(deadline+period, Timer::now());
    std::this_thread::sleep_until(deadline);
  }
}
#endif
