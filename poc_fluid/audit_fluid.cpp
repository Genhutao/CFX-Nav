#define FLUID_NO_MAIN
#include "fluid_serve.cpp"
#include <array>
#include <stdexcept>

// Build like fluid_serve, replacing fluid_serve.cpp with audit_fluid.cpp.
// Run without a listening socket. --ultra also benchmarks the capped 1M preview.
namespace audit {
using Clock = std::chrono::steady_clock;
constexpr int cap = 130000;
constexpr double maxRelativeDrift = 1e-5;

void check(bool ok, const char* what) {
  if (!ok) throw std::runtime_error(what);
}

double validateField() {
  const auto& f = *g.ff;
  double mass = 0;
  for (int v = 0; v < f.V; ++v) {
    const float r = f.rho[v];
    check(std::isfinite(r) && r >= 0, "negative or nonfinite density");
    check(!g.S->blocked[v] || r == 0, "density inside a wall");
    mass += r;
  }
  check(std::isfinite(f.arrived) && f.arrived >= 0, "invalid arrival count");
  const double drift = std::abs(mass + f.arrived - f.spawned) / std::max(1., f.spawned);
  check(drift <= maxRelativeDrift, "mass drift exceeds tolerance");
  return drift;
}

double sample(std::vector<MatPoint>& points) {
  const auto& f = *g.ff;
  const auto start = Clock::now();
  const double mass = materialize(f.rho, f.V, f.W, f.H, points, 777u, cap);
  const double ms = std::chrono::duration<double, std::milli>(Clock::now() - start).count();
  const double actual = f.totalMass();
  check(std::abs(mass - actual) <= 1e-8 * std::max(1., actual), "materialized mass mismatch");
  check(points.size() == (size_t)std::min(cap, (int)std::lround(actual)), "incorrect point count");
  for (auto p : points) {
    check(p.x >= 0 && p.x < f.W && p.y >= 0 && p.y < f.H, "invalid point coordinates");
    check(!g.S->blocked[(int)p.y * f.W + (int)p.x], "point inside a wall");
  }
  return ms;
}

// Count unordered pairs once, including across cell boundaries.
long long overlaps(const std::vector<MatPoint>& points) {
  const auto& f = *g.ff;
  std::vector<int> head(f.V, -1), next(points.size());
  long long pairs = 0;
  for (int i = 0; i < (int)points.size(); ++i) {
    const auto p = points[i];
    const int x = (int)p.x, y = (int)p.y;
    for (int r = std::max(0, y - 1); r <= std::min(f.H - 1, y + 1); ++r)
      for (int c = std::max(0, x - 1); c <= std::min(f.W - 1, x + 1); ++c)
        for (int j = head[r*f.W + c]; j >= 0; j = next[j]) {
          const double dx = p.x - points[j].x, dy = p.y - points[j].y;
          if (dx*dx + dy*dy < 0.16) ++pairs;
        }
    next[i] = head[y*f.W + x];
    head[y*f.W + x] = i;
  }
  return pairs;
}

struct Snapshot {
  std::vector<float> rho;
  std::vector<MatPoint> points;
  double arrived;
};

// Arrival counts for the historical 2k flow run, seed 777 (results_v07_champion.txt).
struct Case { const char* name; double at1000, at1500; };
constexpr Case cases[] = {{"rooms2k",924,1569}, {"open2k",1053,1642},
                          {"maze2k",1061,1653}, {"extreme2k",226,825}};

void scenario(const Case& test, int threads) {
  const char* name = test.name;
  std::vector<Snapshot> reference;
  double drift = 0;
  long long worst = 0;
  int worstAt = 0;
  std::printf("%s", name);
  for (int pass = 0; pass < 2; ++pass) {
    omp_set_num_threads(pass ? threads : 1);
    buildScenario(name, 2000.);
    check(g.ff->spawned == 2000., "unexpected initial mass");
    for (int t = 0; t <= 3000; ++t) {
      if (t) g.ff->step(1.f);
      drift = std::max(drift, validateField());
      if (t % 250) continue;
      std::vector<MatPoint> points;
      sample(points);
      if (!pass) {
        const auto count = overlaps(points);
        if (count > worst) { worst = count; worstAt = t; }
        reference.push_back({g.ff->rho, std::move(points), g.ff->arrived});
      } else {
        const auto& ref = reference[t / 250];
        check(std::memcmp(ref.rho.data(), g.ff->rho.data(), ref.rho.size()*sizeof(float)) == 0,
              "density differs between thread counts");
        check(std::abs(ref.arrived - g.ff->arrived) < 1e-8, "arrival reduction differs");
        check(points.size() == ref.points.size(), "point count differs between thread counts");
        for (size_t i = 0; i < points.size(); ++i)
          check(points[i].x == ref.points[i].x && points[i].y == ref.points[i].y,
                "point order or coordinates differ between thread counts");
        if ((t == 1000 || t == 1500) && std::strcmp(name,"extreme2k")) {
          const double expected = t == 1000 ? test.at1000 : test.at1500;
          const double gap = g.ff->arrived / expected - 1.;
          std::printf(" gap@%d=%+.2f%%",t,gap*100.);
          check(std::abs(gap) <= .05, "arrival gap vs historical flow exceeds 5%");
        }
        if (t == 3000)
          check(g.ff->arrived >= (std::strcmp(name,"extreme2k") ? 1990. : 1200.),
                "3000-tick arrival regression");
        if (t && t % 1000 == 0)
          std::printf(" CSR@%d=%.3f%%", t, 100. * g.ff->arrived / (g.ff->arrived + g.ff->totalMass()));
      }
    }
  }
  std::printf(" peak_pairs=%lld@%d max_rel_drift=%.3g deterministic=PASS\n", worst, worstAt, drift);
}

void wall() {
  buildScenario("open2k", 2000.);
  for (int i = 0; i < 40; ++i) g.ff->step(1.f);
  const auto& f = *g.ff;
  int v = -1;
  for (int y = 3; y < f.H - 3; ++y)
    for (int x = 3; x < f.W / 2; ++x)
      if (v < 0 || f.rho[y*f.W + x] > f.rho[v]) v = y*f.W + x;
  check(v >= 0 && f.rho[v] > 0, "missing occupied brush target");
  const int x = v % f.W, y = v / f.W;
  const double before = f.totalMass();
  const int version = g.mapVer;
  check(!editWall(f.F->gx, f.F->gy, 1, true) && g.mapVer == version &&
        before == f.totalMass(), "goal edit was not rejected atomically");
  check(editWall(x, y, 1, true) && g.S->blocked[v], "wall was not added");
  check(editWall(x, y, 1, true) && g.mapVer == version+1, "duplicate wall advanced map version");
  check(std::abs(before - g.ff->totalMass()) < 1e-4, "wall did not conserve mass");
  validateField();
  std::vector<MatPoint> points;
  sample(points);
  for (int i = 0; i < 100; ++i) { g.ff->step(1.f); validateField(); }
  const double beforeErase = g.ff->totalMass();
  check(editWall(x, y, 1, false) && !g.S->blocked[v], "wall was not erased");
  check(std::abs(beforeErase - g.ff->totalMass()) < 1e-4, "erasing wall did not conserve mass");
  validateField();
  for (int i = 0; i < 100; ++i) { g.ff->step(1.f); validateField(); }
  sample(points);
  std::puts("draw/erase on occupied cell, 100 steps after each edit=PASS");
}

void sweep() {
  omp_set_num_threads(1);
  std::puts("scenario,weight,occCoef,arrived500,arrived1000,arrived1500,arrived2000,arrived2500,arrived3000");
  for (auto test : cases) {
    auto run = [&](float weight, float occ) {
      buildScenario(test.name, 2000.);
      g.ff->aheadWeight = weight;
      g.ff->occCoef = occ;
      std::printf("%s,%.2f,%.2f", test.name, weight, occ);
      for (int t = 1; t <= 3000; ++t) {
        g.ff->step(1.f);
        if (!(t%500)) { validateField(); std::printf(",%.2f",g.ff->arrived); }
      }
      std::puts("");
    };
    run(0,.15f);
    for (float weight : {.60f,.90f,1.f}) for (float occ : {.15f,.19f}) run(weight,occ);
    for (float weight : {.55f,.65f,.75f}) for (float occ : {.17f,.18f}) run(weight,occ);
  }
}

void ultra() {
  buildScenario("ultra600x", 1000000.);
  const auto& f = *g.ff;
  check(f.spawned == 1000000., "unexpected ultra mass");
  validateField();
  std::vector<MatPoint> points;
  sample(points);
  std::array<double, 16> mass{}, counts{};
  auto tile = [&](int x, int y) { return (y*4/f.H)*4 + x*4/f.W; };
  for (int v = 0; v < f.V; ++v) mass[tile(v%f.W, v/f.W)] += f.rho[v];
  for (auto p : points) ++counts[tile((int)p.x, (int)p.y)];
  double maxGap = 0;
  const double total = f.totalMass();
  for (int i = 0; i < 16; ++i)
    maxGap = std::max(maxGap, std::abs(counts[i]/points.size() - mass[i]/total));
  std::printf("ultra600x preview=%zu initial_preview_pairs=%lld max_tile_gap=%.4f pp (limit 2 pp)\n",
              points.size(), overlaps(points), maxGap*100.);
  check(maxGap <= 0.02, "sample differs from initial mass by >2 percentage points in a 4x4 tile");
  std::vector<double> steps, samples;
  for (int i = -3; i < 20; ++i) {
    const auto start = Clock::now();
    g.ff->step(1.f);
    const double ms = std::chrono::duration<double, std::milli>(Clock::now() - start).count();
    const double sampleMs = sample(points);
    validateField();
    if (i >= 0) { steps.push_back(ms); samples.push_back(sampleMs); }
  }
  std::sort(steps.begin(), steps.end());
  std::sort(samples.begin(), samples.end());
  std::printf("ultra600x n=20 step P50/P95=%.3f/%.3f ms preview P50/P95=%.3f/%.3f ms (no network)\n",
              steps[9], steps[18], samples[9], samples[18]);
}
} // namespace audit

int main(int argc, char** argv) {
  if (argc > 2 || (argc == 2 && std::strcmp(argv[1], "--ultra") && std::strcmp(argv[1],"--sweep"))) {
    std::fprintf(stderr, "usage: audit_fluid [--ultra | --sweep]\n");
    return 2;
  }
  try {
    omp_set_dynamic(0);
    if (argc == 2 && !std::strcmp(argv[1],"--sweep")) { audit::sweep(); return 0; }
    omp_set_num_threads(std::max(2, std::min(6, omp_get_max_threads())));
    int threads = 1;
    #pragma omp parallel
    {
      #pragma omp single
      threads = omp_get_num_threads();
    }
    audit::check(threads >= 2, "OpenMP team limited to one thread");
    std::printf("Checks: finite nonnegative density, empty walls, relative drift <= %.1g every tick; "
                "1 vs %d threads and point counts every 250 ticks. d<0.40 pair counts are measurements.\n",
                audit::maxRelativeDrift, threads);
    for (auto test : audit::cases) audit::scenario(test, threads);
    audit::wall();
    if (argc == 2) audit::ultra();
    std::puts("PASS");
    return 0;
  } catch (const std::exception& e) {
    std::fprintf(stderr, "FAIL: %s\n", e.what());
    return 1;
  }
}
