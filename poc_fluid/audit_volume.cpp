// Offline differential test of the two large, single-field solvers.
// Build with the same flags as fluid_serve. No sockets or renderer are used.
#define FLUID_NO_MAIN
#include "fluid_serve.cpp"
#include <array>
#include <climits>
#include <sstream>

namespace {
void require(bool condition,const char* reason) {
  if (!condition) { std::fprintf(stderr,"FAIL %s\n",reason); std::exit(1); }
}

struct Snapshot {
  double active=0,arrived=0,meanCost=0,x=0,y=0,peak=0;
  std::array<double,16> tiles{};
};

Snapshot snapshot(const FluidField& f) {
  Snapshot s;
  double residual=0;
  s.arrived=f.arrived;
  for (int v=0;v<f.V;++v) {
    const double r=f.volumes ? f.volumes->density(v) : f.rho[v];
    if (!r) continue;
    require(std::isfinite(r) && r>0 && !f.S->blocked[v],"invalid or blocked density");
    const int x=v%f.W,y=v/f.W;
    // The large map repeats the same fractional density over two million
    // cells. Compensate summation before comparing with the region totals.
    const double delta=r-residual, total=s.active+delta;
    residual=(total-s.active)-delta;
    s.active=total; s.meanCost+=r*f.F->dist[v]/SCALE;
    s.x+=x*r; s.y+=y*r; s.peak=std::max(s.peak,r);
    s.tiles[(y*4/f.H)*4+x*4/f.W]+=r;
  }
  const double total=std::max(1.,s.active);
  s.x/=total; s.y/=total; s.meanCost/=total;
  return s;
}

void writeReference(const std::string& name,int end) {
  g.useVolumes=false;
  buildScenario(name,defaultMass(name));
  for (int t=0;t<=end;++t) {
    if (t) g.ff->step(1.f);
    if (t!=128 && t!=end && t%500) continue;
    auto s=snapshot(*g.ff);
    std::printf("%s,%d,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f",name.c_str(),t,s.active,s.arrived,
                s.meanCost,s.x,s.y,s.peak);
    for (auto amount:s.tiles) std::printf(",%.3f",amount);
    std::printf("\n"); std::fflush(stdout);
  }
}

double micros(Timer::time_point a,Timer::time_point b) {
  return std::chrono::duration<double,std::micro>(b-a).count();
}
void timing(const char* label,std::vector<double> values) {
  std::sort(values.begin(),values.end());
  auto q=[&](size_t percent) {return values[(values.size()*percent+99)/100-1];};
  std::printf("  %-19s n=%zu P50/P95/P99 %.1f/%.1f/%.1f us\n",
              label,values.size(),q(50),q(95),q(99));
}
// Compare independent raw snapshots with the shared raw + compact path.
// Decode the snapshot with only its immutable dictionary, even at late
// checkpoints when crowded subcell runs account for most of the points.
void checkSnapshotEncoding(const cfx_cpu::MassGrid& grid) {
  constexpr uint32_t cap=130000;
  std::vector<MatPoint> raw(cap),mixed(cap),extra(cap);
  std::vector<int32_t> runs(grid.regions());
  const uint32_t n=grid.sample(raw.data(),cap);
  uint32_t literals=0;
  require(n==grid.sampleRuns(runs.data(),extra.data(),cap,literals,mixed.data()),
          "mixed sample count mismatch");
  require(!std::memcmp(raw.data(),mixed.data(),n*sizeof(MatPoint)),"mixed raw sample mismatch");
  const auto& dict=grid.sampleDictionary();
  uint32_t written=0,offset=0;
  for (uint32_t i=0;i<grid.regions();++i) {
    const uint32_t count=uint32_t(std::abs(runs[i]));
    if (!count) continue;
    require(written+count<=n,"invalid compact run length");
    const void* source=nullptr;
    if (runs[i]<0) {
      require(offset+count<=literals,"invalid compact literal length");
      source=extra.data()+offset;
      offset+=count;
    } else {
      const auto end=i+1<grid.regions() ? grid.sampleOffset(i+1) : dict.size();
      require(grid.sampleOffset(i)+count<=end,"invalid compact dictionary range");
      source=dict.data()+grid.sampleOffset(i);
    }
    require(!std::memcmp(raw.data()+written,source,count*sizeof(MatPoint)),"compact sample mismatch");
    written+=count;
  }
  require(written==n && offset==literals,"incomplete compact snapshot");
}
void bench(FluidField& f,int ticks) {
  std::vector<MatPoint> points;
  std::vector<double> steps,samples,frames;
  for (int t=0;t<ticks+16;++t) {
    auto a=Timer::now();
    f.step(1.f);
    auto b=Timer::now();
    double mass=preview(f,points);
    auto c=Timer::now();
    require(points.size()==size_t(std::min(130000.,mass+.5)),"wrong sample count");
    if (t>=16) {
      steps.push_back(micros(a,b)); samples.push_back(micros(b,c)); frames.push_back(micros(a,c));
    }
    if (t%64==0) for (auto p:points) {
      require(p.x>=0 && p.y>=0 && p.x<f.W && p.y<f.H,"sample outside map");
      require(!f.S->blocked[f.S->id(int(p.x),int(p.y))],"sample inside wall");
    }
  }
  timing("tick",steps); timing("preview",samples); timing("tick + preview",frames);
}

// Additional loads on the existing mega map. Report these separately
// from the two fixed reference trajectories.
void compareLoad(int initial, bool changes) {
  std::vector<Snapshot> fine;
  int door=-1;
  double worstArrival=0, worstTile=0, worstTV=0;
  for (int mode=0;mode<2;++mode) {
    g.useVolumes=mode!=0;
    buildScenario("mega30x",initial);
    auto& f=*g.ff;
    if (changes && !mode) {
      // Choose a reproducible occupied open cell close to the map center.
      int best=INT_MAX;
      for (int v=0;v<f.V;++v) if (f.rho[v]>0) {
        int distance=std::abs(v%f.W-f.W/2)+std::abs(v/f.W-f.H/2);
        if (distance<best) { best=distance; door=v; }
      }
      require(door>=0,"no available test cell");
    }
    for (int tick=0;tick<=10000;++tick) {
      if (changes && (tick==2000 || tick==6000))
        require(editWall(door%f.W,door/f.W,3,tick==2000),"temporary wall failed");
      if (changes && tick==4000) require(f.inject(initial),"load pulse failed");
      if (tick) f.step(1.f);
      if (tick%250) continue;
      const auto s=snapshot(f);
      const double total=initial*(changes && tick>=4000 ? 2. : 1.);
      require(std::abs((s.active+s.arrived)-total)<=1.e-5*total,"wrong variable-load mass");
      if (!mode) { fine.push_back(s); continue; }
      const auto& r=fine[tick/250];
      double gap=100*std::abs(s.arrived-r.arrived)/total;
      double variation=gap;
      worstArrival=std::max(worstArrival,gap);
      for (size_t i=0;i<s.tiles.size();++i) {
        double tile=100*std::abs(s.tiles[i]-r.tiles[i])/total;
        worstTile=std::max(worstTile,tile);
        variation+=tile;
      }
      worstTV=std::max(worstTV,variation*.5);
      if (tick==10000) {
        std::printf("mega30x load=%d changes=%d door=%d, final fine=%.4f%% volume=%.4f%%, "
                    "maximum arrival=%.4f pp tile=%.4f pp TV=%.4f%%\n",
                    initial,int(changes),door,100*r.arrived/total,100*s.arrived/total,
                    worstArrival,worstTile,worstTV);
        std::fflush(stdout);
      }
    }
  }
}

void verify(const std::string& name,const std::filesystem::path& root) {
  const int mass=defaultMass(name);
  const int end=name=="ultra600x" ? 50000 : 10000;
  g.useVolumes=false;
  auto a=Timer::now();
  buildScenario(name,mass);
  auto b=Timer::now();
  std::printf("%s fine, build %.2f ms\n",name.c_str(),micros(a,b)/1000.);
  const auto blocked=g.S->blocked;
  const auto ranks=g.ff->F->dist;
  const auto gx=g.ff->F->gx,gy=g.ff->F->gy;
  const auto initial=g.ff->rho;
  bench(*g.ff,128);
  g.useVolumes=true;
  a=Timer::now();
  buildScenario(name,mass);
  b=Timer::now();
  auto& f=*g.ff;
  require(f.volumes && f.F->gx==gx && f.F->gy==gy,"different goal");
  require(blocked==g.S->blocked && ranks==f.F->dist,"different map or route costs");
  for (int v=0;v<f.V;++v)
    require(std::abs(f.volumes->density(v)-initial[v])<1.e-6,"different injection footprint");
  std::printf("%s volume, side=%d regions=%u, build %.2f ms\n",name.c_str(),f.volumes->side(),
              f.volumes->regions(),micros(a,b)/1000.);
  bench(f,512);
  checkSnapshotEncoding(*f.volumes);
  f.volumes->clear(); f.arrived=f.spawned=0;
  checkSnapshotEncoding(*f.volumes);
  require(f.inject(mass),"reset failed");
  std::ifstream in(root/(name+".csv"));
  require(bool(in),"missing reference CSV");
  std::string row;
  int tick=0,records=0;
  double last=0,peakArrival=0,peakTile=0,peakTV=0,peakMean=0;
  Snapshot ref,s;
  std::vector<MatPoint> points;
  while (std::getline(in,row)) {
    std::replace(row.begin(),row.end(),',',' ');
    std::istringstream fields(row);
    std::string scenario;
    int t=-1;
    fields>>scenario>>t>>ref.active>>ref.arrived>>ref.meanCost>>ref.x>>ref.y>>ref.peak;
    for (auto& amount:ref.tiles) fields>>amount;
    const int expected=records==0 ? 0 : records==1 ? 128 : (records-1)*500;
    require(fields && scenario==name && t==expected && t<=end,"bad reference checkpoint");
    while (tick<t) {f.step(1.f); ++tick;}
    s=snapshot(f);
    if (std::abs(s.active+s.arrived-mass)>=1.e-5 || s.arrived<last)
      std::fprintf(stderr,"tick %d: fine sum %.12f, region sum %.12f, arrived %.12f, expected %d\n",
                   tick,s.active,f.volumes->sum(),s.arrived,mass);
    require(std::abs(s.active+s.arrived-mass)<1.e-5 && s.arrived>=last,"mass drift");
    require(std::abs(f.volumes->sum()-s.active)<1.e-5,"lost volume mass");
    last=s.arrived;
    peakArrival=std::max(peakArrival,std::abs(s.arrived-ref.arrived)*100/mass);
    peakMean=std::max(peakMean,std::abs(s.meanCost-ref.meanCost));
    double tv=0;
    for (size_t i=0;i<s.tiles.size();++i) {
      double gap=std::abs(s.tiles[i]-ref.tiles[i])*100/mass;
      peakTile=std::max(peakTile,gap); tv+=gap;
    }
    peakTV=std::max(peakTV,(tv+std::abs(s.arrived-ref.arrived)*100/mass)*.5);
    ++records;
  }
  require(tick==end,"truncated reference CSV");
  std::printf("  %d checkpoints to %d ticks, final arrivals fine %.4f%% volume %.4f%%\n",
              records,tick,100*ref.arrived/mass,100*s.arrived/mass);
  std::printf("  Max gaps: arrival %.4f pp, one of 16 tiles %.4f pp, TV including goal %.4f%%, mean cost %.2f\n",
              peakArrival,peakTile,peakTV,peakMean);
  require(peakArrival<=5.,"volume arrival curve deviates by more than five percentage points");
  std::puts("  Dense late-state timing");
  bench(f,256);
  checkSnapshotEncoding(*f.volumes);
  std::printf("PASS %s map, goals, exact route costs, initial density, conservation and samples\n",name.c_str());
}
}

int main(int argc,char** argv) {
  omp_set_dynamic(0);
  if (argc==2 && std::string(argv[1])=="--loads") {
    omp_set_num_threads(1);
    compareLoad(12500,false);
    compareLoad(200000,false);
    compareLoad(50000,true);
    std::puts("Additional loads not used for parameter selection");
    compareLoad(25000,false);
    compareLoad(100000,false);
    compareLoad(37500,true);
    std::puts("PASS variable-load wall, injection, nonnegative density and conservation checks");
    return 0;
  }
  if (argc==3 && std::string(argv[1])=="--reference") {
    const std::string name=argv[2];
    if (name!="ultra600x" && name!="mega30x") return 2;
    writeReference(name,name=="ultra600x" ? 50000 : 10000);
    return 0;
  }
  if (argc>2) return 2;
  std::filesystem::path dir=argc>1 ? argv[1] : "poc_fluid/reference";
  verify("mega30x",dir);
  verify("ultra600x",dir);
}
