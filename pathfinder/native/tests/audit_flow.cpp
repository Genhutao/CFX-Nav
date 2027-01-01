// Build with -Ipathfinder/native, the same OpenMP flags as audit_agents and
// cfx_extents.cpp. Select an older core with -I<old>/pathfinder/native to run
// this identical workload on both revisions. The hashes exclude timings and
// work counters so they stay comparable when redundant computations disappear.
// Run --ultra for the large-map comparison. Run --stress only on the new
// core: it exercises out-of-range goals and border bins fixed by this change.
// Run --modes for the native service's flow vs default closed-queue modes.
#include <chrono>
#include <functional>
#include <memory>
#include <queue>
#include <stdexcept>
#include <utility>
#include "cfx_core.cpp"

namespace {
using Clock = std::chrono::steady_clock;
using World = std::unique_ptr<cfx::Sim, decltype(&cfx_destroy)>;

void require(bool ok, const char* reason) {
  if (!ok) throw std::runtime_error(reason);
}

World makeWorld(int w, int h) {
  World world(static_cast<cfx::Sim*>(cfx_create(w,h)), cfx_destroy);
  require(bool(world),"world allocation failed");
  cfx_set_flag(world.get(),"corr",0);
  cfx_set_flag(world.get(),"closedq",0);
  cfx_seed(world.get(),777);
  return world;
}

struct Checksum {
  uint64_t value = 14695981039346656037ull;
  void add(uint32_t v) { value=(value^v)*1099511628211ull; }
  void scalar(float x) {
    uint32_t bits;
    std::memcpy(&bits,&x,sizeof(bits));
    require(std::isfinite(x),"non-finite result");
    add(bits);
  }
  void field(const cfx::Sim& s) {
    add(s.openCount); add(s.nFields);
    for (int j=0;j<s.nFields;++j) {
      const auto& f=s.fields[j];
      add(f.gx); add(f.gy); scalar(f.readiness);
      for (int i=0;i<s.V;++i) {
        add(s.clearance[i]); add(s.wallMask[i]); add(f.dist[i]);
        scalar(f.cost[i]); scalar(f.dirX[i]); scalar(f.dirY[i]);
      }
    }
  }
  void actors(const cfx::Sim& s) {
    add(s.tick); add(s.arrived); add(s.lost); add(s.makespan);
    for (const auto& a:s.agents) {
      add(a.field); add(a.dead); add(a.stuckT); add(a.corr);
      scalar(a.x); scalar(a.y); scalar(a.vx); scalar(a.vy);
      scalar(a.v); scalar(a.ix); scalar(a.iy); scalar(a.travel);
    }
  }
};

// Independent, ordered Dijkstra. An occupied seed is legal in the legacy
// native engine: it can radiate to adjacent walkable cells but isn't walkable.
void checkField(const cfx::Sim& s, const cfx::Field& f) {
  using Step=std::pair<int,int>;
  std::priority_queue<Step,std::vector<Step>,std::greater<Step>> queue;
  std::vector<int> dist(s.V,cfx::IINF);
  const int g=s.id(f.gx,f.gy);
  dist[g]=0;
  queue.push({0,g});
  int reached=0;
  while (!queue.empty()) {
    const auto [d,v]=queue.top();
    queue.pop();
    if (dist[v]!=d) continue;
    reached+=!s.blocked[v];
    const int x=v%s.w,y=v/s.w;
    for (int dy=-1;dy<=1;++dy) for (int dx=-1;dx<=1;++dx) {
      if ((!dx && !dy) || !s.inb(x+dx,y+dy)) continue;
      const int u=s.id(x+dx,y+dy);
      if (s.blocked[u]) continue;
      if (dx && dy && (s.blocked[v+dx] || s.blocked[v+dy*s.w])) continue;
      const int candidate=d+(dx && dy ? 1414 : 1000)-30*(s.clearance[u]-1);
      if (candidate<dist[u]) {
        dist[u]=candidate;
        queue.push({candidate,u});
      }
    }
  }
  require(dist==f.dist,"distance mismatch against independent heap search");
  require(f.readiness==(s.openCount ? float(reached)/s.openCount : 0.f),"readiness mismatch");
  for (int i=0;i<s.V;++i) {
    const bool open=!s.blocked[i] && dist[i]<cfx::IINF;
    require(f.cost[i]==(open ? float(dist[i])/1000.f : 1e9f),"cost mismatch");
    require(std::isfinite(f.dirX[i]) && std::isfinite(f.dirY[i]),"non-finite direction");
    if (!open) require(!f.dirX[i] && !f.dirY[i],"direction into a wall");
  }
}

void checkTopology(const cfx::Sim& s) {
  int open=0;
  for (int y=0;y<s.h;++y) for (int x=0;x<s.w;++x) {
    const int i=s.id(x,y);
    open+=!s.blocked[i];
    auto blocked=[&](int dx,int dy) {
      return !s.inb(x+dx,y+dy) || s.blocked[s.id(x+dx,y+dy)];
    };
    int clearance=4;
    for (int dy=-3;dy<=3;++dy) for (int dx=-3;dx<=3;++dx) {
      if (s.inb(x+dx,y+dy) && blocked(dx,dy))
        clearance=std::min(clearance,std::max(std::abs(dx),std::abs(dy)));
    }
    require(s.clearance[i]==clearance,"clearance mismatch");
    int mask=blocked(0,0) ? 255 : 0;
    for (int d : {-1,1}) {
      if (blocked(d,0)) mask|=d<0 ? 1 : 2;
      if (blocked(0,d)) mask|=d<0 ? 4 : 8;
      for (int k : {-1,1})
        if (!blocked(d,0) && !blocked(0,k) && blocked(d,k))
          mask|=16<<((k==1)*2+(d==1));
    }
    require(s.wallMask[i]==mask,"corner mask mismatch");
  }
  require(open==s.openCount,"open cell count mismatch");
}

void irregular() {
  cfx::Rng rng{137};
  Checksum digest;
  for (int w : {1,2,3,7,24,34,65,127}) for (int h : {1,2,7,33}) {
    auto world=makeWorld(w,h);
    auto& s=*world;
    for (int fill : {0,4,18,42,78,100}) {
      for (auto& b:s.blocked) b=uint8_t(rng.irange(0,99)<fill);
      cfx::recountOpen(s);
      checkTopology(s);
      cfx_set_goal(&s,0,rng.irange(0,w-1),rng.irange(0,h-1));
      checkField(s,s.fields[0]);
      digest.field(s);
      cfx_set_blocked(&s,0,0,!s.blocked[0]);
      cfx_step(&s,16.7f);
      checkTopology(s);
      checkField(s,s.fields[0]);
      digest.field(s);
    }
  }
  std::printf("PASS heap, topology, painted walls, random rectangles, digest=%llu\n",
              (unsigned long long)digest.value);
}

void checkBins(const cfx::Sim& s) {
  // Reconstruct the mask from the counts, including the corners. The order
  // here is the scalar separation visit order prior to its 16-contact cap.
  const int delta[9][2]={{0,0},{1,0},{-1,0},{0,1},{0,-1},
                         {1,1},{1,-1},{-1,1},{-1,-1}};
  for (int v:s.activeCells) {
    int mask=0;
    for (int k=0;k<9;++k) {
      const int x=v%s.w+delta[k][0], y=v/s.w+delta[k][1];
      if (s.inb(x,y) && s.grid[s.id(x,y)].count>0) mask|=1<<k;
    }
    require(s.grid[v].cur==mask,"occupied neighbour order or border mismatch");
  }
}

void slots() {
  auto world=makeWorld(96,54);
  auto& s=*world;
  cfx_scenario(&s,"cross2k");
  cfx_seed(&s,777);
  cfx_scenario(&s,"rooms2k");
  cfx_clear_agents(&s);
  require(s.nFields==1,"scenario retained old goal count");
  cfx_set_goal(&s,7,-1,0);
  cfx_set_goal(&s,7,0,s.h);
  require(s.nFields==1,"off-map goal changed field count");
  cfx_set_goal(&s,7,s.fields[0].gx,s.fields[0].gy);
  require(s.nFields==8,"sparse goal activation failed");
  std::vector<uint8_t> heat(s.V);
  for (int j=1;j<7;++j) {
    const auto& f=s.fields[j];
    require(f.gx==-1 && f.gy==-1,"unassigned goal inherited old coordinates");
    require(cfx_field_heat(&s,j,heat.data())==s.V,"unassigned heat map missing");
    for (int i=0;i<s.V;++i)
      require(f.dist[i]==cfx::IINF && heat[i]==(s.blocked[i]?0:255),
              "unassigned goal inherited reachable cells");
  }
  checkField(s,s.fields[7]);
  cfx_set_blocked_brush(&s,12,15,2,1);
  cfx_set_goal(&s,7,12,15);
  cfx_step(&s,16.7f);
  checkTopology(s);
  checkField(s,s.fields[0]);
  checkField(s,s.fields[7]);
  cfx_scenario(&s,"mega30x");
  cfx_scenario(&s,"oppose2k");
  checkField(s,s.fields[0]);
  checkField(s,s.fields[1]);
  std::puts("PASS goal gaps, stale heat maps, blocked goals and map resizing");
}

#ifdef CFX_BATCHED_SEPARATION
// Compare each accepted lane with the scalar walk. Build buckets in reverse
// order so that actor indices differ from the intended neighbour order.
void checkBatches() {
  constexpr int offsets[9]={0,1,-1,5,-5,6,-4,4,-6};
  constexpr float hardD2=.44f*.44f;
  auto world=makeWorld(5,5);
  auto& s=*world;
  cfx::SeparationBatch batch;
  cfx::Rng rng{3719};
  int fallback=0,prefix=0,tailSelf=0;
  for (int n=2;n<=80;++n) for (int r=0;r<10;++r) {
    const int center=r==0 ? n : rng.irange(2,n);
    int counts[9]={center};
    for (int i=center;i<n;++i) ++counts[rng.irange(1,8)];
    unsigned occupied=0;
    s.hotAgents.clear();
    for (int k=8;k>=0;--k) {
      const int v=12+offsets[k];
      s.grid[v]={int(s.hotAgents.size()),counts[k],0};
      if (counts[k]) occupied|=1u<<k;
      for (int i=0;i<counts[k];++i) {
        cfx::HotAgent o{};
        o.x=float(v%5)+rng.next();
        o.y=float(v/5)+rng.next();
        o.group=rng.irange(0,3);
        s.hotAgents.push_back(o);
      }
    }
    batch.gather(s,12,occupied,offsets);
    require(batch.count==std::min(n,32) && batch.truncated==(n>32),"batch size or spill");
    for (int self=0;self<center;++self) {
      const int oi=s.grid[12].start+self;
      const auto& a=s.hotAgents[oi];
      const uint32_t skip=r%2 ? a.group : UINT32_MAX;
      const bool handled=batch.classify(a,self,skip,hardD2);
      uint32_t hard=0,soft=0,cohesive=0;
      int checked=0,j=0;
      for (int k=0;k<9;++k) for (int i=0;i<counts[k] && j<32;++i,++j) {
        const int si=s.grid[12+offsets[k]].start+i;
        require(batch.index[j]==si,"batch order differs from scalar walk");
        if (si==oi || checked>=16) continue;
        const auto& o=s.hotAgents[si];
        if (o.group==skip) continue;
        const float dx=a.x-o.x,dy=a.y-o.y,d2=dx*dx+dy*dy;
        if (d2>=1.44f) continue;
        ++checked;
        if (d2<hardD2) hard|=1u<<j;
        else if (d2<(checked<=6 ? 1.f : .64f)) soft|=1u<<j;
        if (checked<=6 && d2<1.f) cohesive|=1u<<j;
      }
      require(handled==(n<=32 || checked==16),"incomplete batch accepted or full batch lost");
      if (!handled) { ++fallback; continue; }
      prefix+=n>32;
      tailSelf+=self>=32;
      require(batch.hard==hard && batch.soft==soft && batch.cohesive==cohesive,
              "batch changed the first 16 contacts or the first 6 cohesion candidates");
    }
  }
  require(prefix && fallback && tailSelf,"missing dense batch coverage");
  std::puts("PASS scalar vs batched neighbours, partial vectors, self exclusion and spill");
}
#endif

void stress() {
  slots();
#ifdef CFX_BATCHED_SEPARATION
  checkBatches();
#endif
  const int workers=omp_get_max_threads();
  for (int w : {41,257}) {
    // 257x257 exceeds the packed threshold. Its row starts touch every
    // bit offset and the last word contains just one logical cell.
    auto a=makeWorld(w,w);
    auto b=makeWorld(w,w);
    const int count=(w>100 ? 9300 : 420);
    for (auto* world:{a.get(),b.get()}) {
      cfx::recountOpen(*world);
      cfx_set_goal(world,0,w/2,w/2);
      for (int y : {0,1,w-2,w-1}) for (int x : {0,1,30,31,32,33,w-2,w-1})
        require(cfx_spawn(world,float(x),float(y),0)>=0,"border spawn failed");
      cfx_spawn_mass(world,count);
      require(world->agents.size()==size_t(count+32),"stress population mismatch");
    }
    for (int tick=0;tick<32;++tick) {
      if (tick%5==1) for (auto* world:{a.get(),b.get()})
        cfx_set_blocked_brush(world,30,13,3,(tick/5)%2==0);
      omp_set_num_threads(1);
      cfx_step(a.get(),16.7f);
      omp_set_num_threads(tick&1 ? workers : std::min(workers,2));
      cfx_step(b.get(),16.7f);
      checkBins(*a); checkBins(*b);
      Checksum left,right;
      left.actors(*a); right.actors(*b);
      require(left.value==right.value,"flow traces differ across team sizes");
    }
    checkTopology(*a); checkField(*a,a->fields[0]);
    omp_set_num_threads(workers);
    std::printf("PASS %dx%d border, sparse bins, edits and team changes\n",w,w);
  }
}

template<typename F> double timed(F f) {
  auto start=Clock::now();
  f();
  return std::chrono::duration<double,std::micro>(Clock::now()-start).count();
}

struct Samples {
  std::vector<double> values;
  template<typename F> void sample(F f) { values.push_back(timed(f)); }
  double percentile(int k) {
    std::sort(values.begin(),values.end());
    return values[(values.size()*k+99)/100-1];
  }
  void print(const char* name, const char* op) {
    std::printf("%s,%s,%llu,%.2f,%.2f,%.2f\n",name,op,
                (unsigned long long)values.size(),percentile(50),percentile(95),percentile(99));
  }
};

// Compare the two *native* implementations, both with persistent actor IDs.
// closed adds corridor extraction, rider queues and within-queue separation
// rules to the same potential field. It is the native HTTP server default.
constexpr int warmup=32, measured=600, rounds=3;
constexpr float tickMs=16.7f;

World modeWorld(const char* map, bool closed) {
  auto world=makeWorld(96,54);
  cfx_set_flag(world.get(),"closedq",1);
  cfx_set_flag(world.get(),"corr",int(closed));
  require(cfx_scenario(world.get(),map)==2000,"unexpected mode population");
  return world;
}

uint64_t initialState(const cfx::Sim& s) {
  Checksum h;
  h.add(s.w); h.add(s.h); h.add(s.rng.s);
  for (auto b:s.blocked) h.add(b);
  h.field(s); h.actors(s);
  for (const auto& a:s.agents) {
    h.scalar(a.speed); h.scalar(a.optimal); h.add(a.spawnTick);
  }
  return h.value;
}

// Re-bin the final, settled positions. The engine's separation bins are a
// pre-correction snapshot and cannot be used to audit post-step overlaps.
struct Quality {
  std::vector<int> heads,links;
  std::vector<uint8_t> touched;
  int64_t pairs=0,live=0,inPairs=0,insideWall=0;
  int peakStuck=0;
  explicit Quality(const cfx::Sim& s)
      :heads(s.V),links(s.agents.size()),touched(s.agents.size()) {}
  void observe(const cfx::Sim& s) {
    std::fill(heads.begin(),heads.end(),-1);
    std::fill(touched.begin(),touched.end(),0);
    int stuck=0;
    for (int i=0;i<int(s.agents.size());++i) {
      const auto& a=s.agents[i];
      if (a.dead) continue;
      require(a.x>=0 && a.y>=0 && a.x<s.w && a.y<s.h,"invalid agent position");
      const int x=int(a.x), y=int(a.y), v=s.id(x,y);
      ++live;
      insideWall+=s.blocked[v]!=0;
      stuck+=a.stuckT>240;
      // Only earlier actors are in the bins. Each unordered pair counts
      // once, at the same <0.40 threshold as computeOverlapsDetailed in Go.
      for (int yy=std::max(0,y-1);yy<=std::min(s.h-1,y+1);++yy)
        for (int xx=std::max(0,x-1);xx<=std::min(s.w-1,x+1);++xx)
          for (int j=heads[s.id(xx,yy)];j>=0;j=links[j]) {
            const auto& b=s.agents[j];
            const double dx=a.x-b.x, dy=a.y-b.y;
            if (dx*dx+dy*dy<.40*.40) {
              ++pairs;
              touched[i]=touched[j]=1;
            }
          }
      links[i]=heads[v]; heads[v]=i;
    }
    peakStuck=std::max(stuck,peakStuck);
    inPairs+=std::count(touched.begin(),touched.end(),uint8_t(1));
  }
};

void compareModes(const char* map) {
  Samples p50[2],p95[2];
  uint64_t initial=0,trace[2]{};
  for (int r=0;r<rounds;++r) {
    World sims[]={modeWorld(map,false),modeWorld(map,true)};
    if (!r) initial=initialState(*sims[0]);
    Samples cost[2];
    Checksum h[2];
    for (int k=0;k<2;++k) {
      require(initialState(*sims[k])==initial,"different input map, field or actors");
      cost[k].values.reserve(measured);
    }
    for (int t=0;t<warmup+measured;++t) {
      for (int i=0;i<2;++i) {
        const int k=(i+t+r)&1;
        auto advance=[&]{ cfx_step(sims[k].get(),tickMs); };
        if (t<warmup) advance(); else cost[k].sample(advance);
      }
      for (int k=0;k<2;++k) h[k].actors(*sims[k]); // never timed
    }
    for (int k=0;k<2;++k) {
      if (!r) trace[k]=h[k].value;
      require(trace[k]==h[k].value,"non-reproducible trajectory for same mode");
      p50[k].values.push_back(cost[k].percentile(50));
      p95[k].values.push_back(cost[k].percentile(95));
    }
  }
  // Keep quality accounting outside the timed runs. Fewer live actors
  // after arrivals should not dominate the cost of the measurement window.
  const int horizon=std::strcmp(map,"extreme2k")==0 ? 6000 : 3000;
  for (int k=0;k<2;++k) {
    auto s=modeWorld(map,k!=0);
    require(initialState(*s)==initial,"quality replay input changed");
    Quality q(*s);
    Checksum h;
    for (int t=0;t<warmup+measured;++t) {
      cfx_step(s.get(),tickMs);
      h.actors(*s);
      if (t>=warmup) q.observe(*s);
    }
    require(h.value==trace[k],"quality replay deviated from timed trajectory");
    const int arrived=s->arrived,lost=s->lost;
    while (s->tick<horizon) cfx_step(s.get(),tickMs);
    int active=0,stuck=0;
    for (const auto& a:s->agents) if (!a.dead) {
      ++active;
      stuck+=a.stuckT>240;
    }
    require(q.live>0 && active+s->arrived+s->lost==2000,"population mismatch");
    std::printf("%s,%s,%llu,%.2f,%.2f,%d,%d,%.3f,%.3f,%lld,%d,%d,%d,%d,%d,%d\n",
                map,k?"closed":"flow",(unsigned long long)initial,
                p50[k].percentile(50),p95[k].percentile(50),arrived,lost,
                double(q.pairs)/measured,100.*q.inPairs/q.live,(long long)q.insideWall,
                q.peakStuck,horizon,s->arrived,s->lost,active,stuck);
    std::fflush(stdout);
  }
}

void modes() {
  std::printf("# native CPU, 2000 actors, seed=777, dt=%.1f ms, warmup=%d, measured=%d, "
              "median of %d per-run nearest ranks; quality on measured ticks only\n",
              tickMs,warmup,measured,rounds);
  std::puts("map,mode,input_hash,p50_us,p95_us,arrived_632,lost_632,pairs_lt_0.40_per_tick,"
            "live_actor_ticks_in_pairs_pct,wall_center_actor_ticks,peak_stuck_gt_240,"
            "end_tick,end_arrived,end_lost,end_alive,end_stuck_gt_240");
  for (const char* map:{"rooms2k","maze2k","open2k","extreme2k","oppose2k","cross2k"})
    compareModes(map);
}

void bench(const char* name, int ticks, int n) {
  auto world=makeWorld(96,54);
  auto& s=*world;
  const double first=timed([&]{ cfx_scenario(&s,name); });
  require(!s.agents.empty(),"empty benchmark");
  auto& f=s.fields[0];
  Checksum digest;
  digest.field(s);
  const auto mapHash=digest.value;
  Samples build,topology,step;
  for (int i=0;i<n;++i) {
    topology.sample([&]{ cfx::recountOpen(s); });
    build.sample([&]{ cfx::computeField(s,f); });
  }
  Checksum after;
  after.field(s);
  require(mapHash==after.value,"re-solve changed field");
  for (int t=0;t<ticks;++t) {
    step.sample([&]{ cfx_step(&s,16.7f); });
    digest.actors(s);
  }
  long long bytes=0;
  for (const auto& field:s.fields)
    bytes+=4ll*(field.cost.size()+field.dist.size()+field.dirX.size()+
                field.dirY.size()+field.cellCorr.size());
  std::printf("%s actors=%llu arrived=%d lost=%d field=%llu traces=%llu field_bytes=%lld scenario_us=%.2f\n",
              name,(unsigned long long)s.agents.size(),s.arrived,s.lost,
              (unsigned long long)mapHash,(unsigned long long)digest.value,bytes,first);
  topology.print(name,"topology");
  build.print(name,"field");
  step.print(name,"step");
  std::fflush(stdout);
}
} // namespace

int main(int argc, char** argv) {
  try {
    const bool ultra=argc==2 && std::strcmp(argv[1],"--ultra")==0;
    const bool full=argc==2 && std::strcmp(argv[1],"--stress")==0;
    const bool compare=argc==2 && std::strcmp(argv[1],"--modes")==0;
    if (argc!=1 && !ultra && !full && !compare) return 2;
    omp_set_dynamic(0);
    omp_set_num_threads(std::min(6,omp_get_max_threads()));
    if (compare) {
      modes();
      return 0;
    }
    irregular();
    if (full) {
      stress();
      return 0;
    }
    std::puts("map,stage,n,p50_us,p95_us,p99_us");
    for (const char* n:{"rooms2k","maze2k","open2k","extreme2k","oppose2k","cross2k"})
      bench(n,300,80);
    bench("mega30x",36,25);
    if (ultra) bench("ultra600x",36,11);
  } catch (const std::exception& e) {
    std::fprintf(stderr,"FAIL: %s\n",e.what());
    return 1;
  }
}
