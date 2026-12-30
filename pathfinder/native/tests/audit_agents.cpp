// Build separately from cgo. Including the core lets this test inspect every
// actor without adding any state or test functions to the public runtime.
#include <chrono>
#include <array>
#include <exception>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <thread>
#define CFX_AUDIT_TEAMS
#include "../cfx_core.cpp"

namespace {
using Clock = std::chrono::steady_clock;
using World = std::unique_ptr<cfx::Sim, decltype(&cfx_destroy)>;

uint32_t bits(float x) {
  uint32_t value;
  std::memcpy(&value, &x, sizeof(value));
  return value;
}

World world(const char* name, int extra, int threads) {
  omp_set_num_threads(threads);
  World sim(static_cast<cfx::Sim*>(cfx_create(96,54)), cfx_destroy);
  if (!sim) throw std::runtime_error("cannot allocate world");
  cfx_seed(sim.get(), 777);
  cfx_set_flag(sim.get(), "corr", 1);
  cfx_set_flag(sim.get(), "closedq", 1);
  cfx_scenario(sim.get(), name);
  if (extra) cfx_spawn_mass(sim.get(), extra);
  if (sim->agents.size() != size_t(2000 + extra)) throw std::runtime_error("unexpected actor count");
  return sim;
}

uint64_t check(const char* name, int extra, int ticks, int workers, bool report=true, bool switchTeams=false) {
  auto a = world(name, extra, 1);
  auto b = world(name, extra, workers);
  const int requested[] = {6, 2, 6};
  int actual[3]{};
  std::vector<double> times;
  times.reserve(ticks);
  uint64_t hash = 14695981039346656037ull;
  auto mix = [&](uint32_t v) { hash = (hash ^ v) * 1099511628211ull; };
  for (int t = 0; t < ticks; ++t) {
    if (extra && (t == 40 || t == 65 || t == 80)) {
      // Exercise mode changes while corridor ids from the previous mode exist.
      for (auto* sim : {a.get(), b.get()}) {
        cfx_set_flag(sim, "corr", t != 40);
        cfx_set_flag(sim, "closedq", t != 65);
      }
    }
    omp_set_num_threads(1);
    cfx_step(a.get(), 16.7f);
    const int stage = std::min(t / 12, 2);
    omp_set_num_threads(switchTeams ? requested[stage] : workers);
    b->observedCorridorTeam = 0;
    const auto start = Clock::now();
    cfx_step(b.get(), 16.7f);
    const auto end = Clock::now();
    actual[stage] = std::max(actual[stage], b->observedCorridorTeam);
    times.push_back(std::chrono::duration<double, std::micro>(end-start).count());
    if (a->agents.size() != b->agents.size() || a->arrived != b->arrived ||
        a->lost != b->lost || a->midEntry != b->midEntry) {
      std::fprintf(stderr, "%s tick %d: different counters\n", name, t+1);
      throw std::runtime_error("counter mismatch");
    }
    for (size_t i = 0; i < a->agents.size(); ++i) {
      const auto& x = a->agents[i];
      const auto& y = b->agents[i];
      if (!std::isfinite(x.x) || !std::isfinite(x.y) || !std::isfinite(x.vx) ||
          !std::isfinite(x.vy) || bits(x.x)!=bits(y.x) || bits(x.y)!=bits(y.y) ||
          bits(x.vx)!=bits(y.vx) || bits(x.vy)!=bits(y.vy) ||
          x.corr!=y.corr || x.dead!=y.dead || x.field!=y.field) {
        std::fprintf(stderr, "%s tick %d: actor %zu\n", name, t+1, i);
        throw std::runtime_error("invalid or different state");
      }
      mix(bits(x.x)); mix(bits(x.y)); mix(bits(x.vx)); mix(bits(x.vy));
      mix(uint32_t(x.corr)); mix(uint32_t(x.dead)); mix(uint32_t(x.field));
    }
    mix(uint32_t(a->midEntry)); mix(uint32_t(a->arrived)); mix(uint32_t(a->lost));
  }
  if (switchTeams) {
    bool limited = false;
    for (int i=0; i<3; ++i) {
      if (actual[i]<1 || actual[i]>requested[i])
        throw std::runtime_error("corridor loop missing or invalid team");
      limited |= actual[i]<requested[i];
    }
    std::printf("PASS %s %d actors, same world, requested 6/2/6, observed %d/%d/%d%s, mode changes\n",
                name, 2000+extra, actual[0], actual[1], actual[2], limited ? " (runtime limited)" : "");
  }
  if (!report) return hash;
  std::sort(times.begin(), times.end());
  auto percentile = [&](size_t p) { return times[(times.size()*p+99)/100-1]; };
  std::printf("%s,%lld,%lld,%lld,%llu,%.2f,%.2f,%.2f,%d,%d\n", name,
    (long long)b->arrived, (long long)b->lost, (long long)b->midEntry,
    (unsigned long long)hash, percentile(50), percentile(95), percentile(99),
    2000+extra, ticks);
  std::fflush(stdout);
  return hash;
}

// Each game owns its field scratch, corridor sort buffers and size metadata.
uint64_t independentWorld(int index) {
  const char* names[]={"rooms2k","cross2k","maze2k","open2k"};
  const char* name=names[index];
  auto sim=world(name,0,1);
  const float size=float(index+1);
  cfx_extents_enable(sim.get(),1);
  if (cfx_extents_set_agent_size(sim.get(),17,size,size)!=0)
    throw std::runtime_error("could not set actor extents");
  // Step the configured instance itself while other worlds own the same IDs.
  uint64_t hash=14695981039346656037ull;
  for (int t=0;t<32;++t) {
    cfx_step(sim.get(),16.7f);
    for (const auto& actor:sim->agents) {
      hash=(hash^bits(actor.x))*1099511628211ull;
      hash=(hash^bits(actor.y))*1099511628211ull;
    }
  }
  float w=0,h=0;
  if (!cfx_extents_is_enabled(sim.get()) ||
      cfx_extents_get_agent_size(sim.get(),17,&w,&h,nullptr)!=0 || w!=size || h!=size ||
      cfx_extents_can_pass_cell(sim.get(),17,-1)!=0)
    throw std::runtime_error("world extent state changed");
  cfx_extents_cleanup(sim.get());
  if (cfx_extents_is_enabled(sim.get()) ||
      cfx_extents_get_agent_size(sim.get(),17,&w,&h,nullptr)!=0 || w!=1.f || h!=1.f)
    throw std::runtime_error("extent reset failed");
  return hash;
}

void lifecycle() {
  auto sim=world("rooms2k",0,1);
  auto& s=*sim;
  cfx_extents_enable(&s,1);
  auto brush=[&] { cfx_set_blocked(&s,16,11,!s.blocked[s.id(16,11)]); };
  auto checkSize=[&] {
    float w=0,h=0;
    if (!cfx_extents_is_enabled(&s) ||
        cfx_extents_get_agent_size(&s,17,&w,&h,nullptr)!=0 || w!=1.f || h!=1.f)
      throw std::runtime_error("reused actor ID inherited old dimensions");
  };
  auto checkRiders=[&] {
    for (int i=0;i<s.nFields;++i) {
      const auto& f=s.fields[i];
      if (!f.activeCorrs.empty()) throw std::runtime_error("stale active corridor list");
      for (const auto& c:f.corrs)
        if (c.jamScore!=0 || !c.members.empty()) throw std::runtime_error("stale rider state");
    }
  };
  for (const char* name:{"oppose2k","cross2k","open2k"}) {
    brush();
    for (int i=0;i<16;++i) cfx_step(&s,16.7f);
    if (s.lastCorrRebuild!=15 || s.corrDirty) throw std::runtime_error("bad rebuild clock");
    cfx_set_flag(&s,"corr",0);
    checkRiders();
    for (const auto& actor:s.agents)
      if (actor.corr!=-1) throw std::runtime_error("corridor id active during flow");
    if (cfx_extents_set_agent_size(&s,17,3.f,3.f)) throw std::runtime_error("extent set failed");
    brush(); // A second edit is pending when the same-sized map is replaced.
    cfx_seed(&s,777);
    cfx_scenario(&s,name);
    checkSize();
    if (s.tick || s.lastCorrRebuild || s.mapDirty || !s.corrDirty)
      throw std::runtime_error("scenario inherited old map clock or edits");
    for (int i=0;i<s.nFields;++i) {
      const auto& f=s.fields[i];
      if (!f.corrs.empty() || std::any_of(f.cellCorr.begin(),f.cellCorr.end(),[](int c){return c!=-1;}))
        throw std::runtime_error("scenario inherited old corridors");
    }
    cfx_set_flag(&s,"corr",1);
    auto fresh=world(name,0,1);
    if (s.corrDirty || s.nFields!=fresh->nFields) throw std::runtime_error("deferred rebuild missed");
    for (int i=0;i<s.nFields;++i)
      if (s.fields[i].cellCorr!=fresh->fields[i].cellCorr ||
          s.fields[i].corrs.size()!=fresh->fields[i].corrs.size())
        throw std::runtime_error("re-enabled corridors differ from fresh scenario");
  }
  cfx_set_flag(&s,"corr",0);
  brush();
  cfx_set_flag(&s,"corr",1);
  cfx_step(&s,16.7f);
  if (s.mapDirty || s.corrDirty || s.lastCorrRebuild!=s.tick)
    throw std::runtime_error("mode change missed pending edit");
  if (cfx_extents_set_agent_size(&s,17,2.f,2.f)) throw std::runtime_error("extent set failed");
  cfx_clear_agents(&s);
  checkSize();
  checkRiders();
  if (!s.agents.empty() || s.arrived || s.lost || s.travelSum || s.optimalSum || s.makespan)
    throw std::runtime_error("clear retained actor statistics");
  std::puts("PASS scenario, corridor clock, pending edits, clear and actor ID reuse");
}

void stress() {
  lifecycle();
  // Exercise the native runtime retiring workers after a parallel bucket sort.
  // Previously this could fail in a thread-local destructor on MinGW.
  for (const char* name : {"rooms2k","cross2k"}) {
    check(name,8000,96,6,false,true);
    std::fflush(stdout);
  }
  std::array<uint64_t,4> reference{}, actual{};
  std::array<std::exception_ptr,4> errors{};
  for (int i=0;i<4;++i) reference[i]=independentWorld(i);
  std::array<std::thread,4> jobs;
  for (int i=0;i<4;++i) jobs[i]=std::thread([&,i] {
    try { actual[i]=independentWorld(i); }
    catch (...) { errors[i]=std::current_exception(); }
  });
  for (auto& job:jobs) job.join();
  for (auto& e:errors) if (e) std::rethrow_exception(e);
  if (reference!=actual) throw std::runtime_error("parallel world state differs");
  std::puts("PASS four independent actor worlds, sizes, cleanup and serial equivalence");
}
}

int main(int argc,char** argv) {
  try {
    omp_set_dynamic(0);
    if (argc==2 && !std::strcmp(argv[1],"--stress")) {
      stress();
      return 0;
    }
    if (argc!=1) return 2;
    const int workers = std::max(2, std::min(6, omp_get_max_threads()));
    std::printf("CPU actor audit, comparing one thread with up to %d threads\n", workers);
    std::puts("map,arrived,lost,mid_entry,state_hash,p50_us,p95_us,p99_us,actors,ticks");
    for (const char* name : {"rooms2k","maze2k","open2k","extreme2k","oppose2k","cross2k"})
      check(name, 0, 300, workers);
    check("rooms2k", 2400, 120, workers);
    check("cross2k", 2400, 120, workers);
    std::puts("PASS: actor trajectories match at every tick.");
  } catch (const std::exception& e) {
    std::fprintf(stderr, "FAIL: %s\n", e.what());
    return 1;
  }
}
