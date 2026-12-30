#pragma once
// Connected finite volumes for crowd density. This file is deliberately independent
// of the web server, operating system, graphics APIs and OpenMP.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <numeric>
#include <stdexcept>
#include <vector>

namespace cfx_cpu {

constexpr uint32_t unreachable = UINT32_MAX;

struct XY { float x,y; };

class MassGrid {
    struct Link {
        uint32_t a, b;
        float rate, split, drag;
    };
    struct Region {
        uint32_t first, count;
        uint32_t sample, cached;
    };
    struct Part {
        uint32_t first, count, low, high;
        double mean;
    };
    struct SpawnBand { uint32_t low, high, selected; };
    struct Exit { uint32_t to; double weight; };
    struct Queue { double held=0; double capture=0; };
    int width_ = 0, side_ = 0;
    uint32_t sinks_ = 0, moving_ = 0;
    double initial_ = 0., arrived_ = 0., minimumSpeed_ = .25;
    // Track the live balance independently. A small new deposit can be below
    // the spacing between representable doubles at the lifetime total.
    double remaining_ = 0., peak_ = 0.;
    double spawnError_ = 0., liveError_ = 0.;
    static void accumulate(double& value,double& error,double delta) {
        const double adjusted=delta-error;
        const double next=value+adjusted;
        error=(next-value)-adjusted;
        value=next;
    }
    void deposit(double amount) {
        accumulate(initial_,spawnError_,amount);
        accumulate(remaining_,liveError_,amount);
        peak_=std::max(peak_,remaining_);
    }
    // cells_ holds linear IDs while building, then packed (y << 16) | x.
    // Keep the same 4 bytes per cell without division in the sampling loop.
    std::vector<uint32_t> owner_, cells_;
    std::vector<Region> regions_;
    std::vector<SpawnBand> spawnBands_;
    uint32_t lastThreshold_=0, eligibleCount_=0;
    bool haveThreshold_=false;
    std::vector<Link> links_;
    std::vector<double> mass_;
    std::vector<Queue> queues_;
    double releasePerCell_=0.;
    std::vector<XY> samples_;

    static uint32_t mix(uint32_t n) {
        n ^= n >> 16; n *= 0x7feb352du;
        n ^= n >> 15; n *= 0x846ca68bu;
        return n ^ (n >> 16);
    }

    template<class Point>
    void emit(const Region& r, Point* dst, uint32_t count) const {
        if (count <= r.cached) {
            std::memcpy(dst, samples_.data()+r.sample, count*sizeof(XY));
            return;
        }
        if (count <= r.count) {
            std::memcpy(dst, samples_.data()+r.sample, r.cached*sizeof(XY));
            for (uint32_t i = r.cached; i < count; ++i) {
                const uint32_t v = cells_[r.first+i];
                dst[i] = {float(v&65535u)+.5f, float(v>>16)+.5f};
            }
            return;
        }
        // More samples than cells. Give every cell a regular subgrid and
        // distribute remainders in the same deterministic permutation.
        const uint32_t per = count / r.count, extra = count % r.count;
        const int small = int(std::ceil(std::sqrt(double(per))));
        const int large = int(std::ceil(std::sqrt(double(per+1))));
        for (uint32_t i = 0; i < r.count; ++i) {
            const uint32_t v = cells_[r.first+i];
            const int x = v&65535u, y = v>>16;
            const int slots = int(per) + (i < extra);
            if (slots==1) { *dst++={x+.5f,y+.5f}; continue; }
            if (slots<=4) {
                *dst++={x+.25f,y+.25f};
                *dst++={x+.75f,y+.25f};
                if (slots>=3) *dst++={x+.25f,y+.75f};
                if (slots==4) *dst++={x+.75f,y+.75f};
                continue;
            }
            const int columns = i < extra ? large : small;
            const float pitch = 1.f/columns;
            // At the largest legal coordinates the final subcell can round
            // onto the next tile. Clamp inside the original cell in float32.
            const float maxX=columns<128 ? x+1.f : std::nextafter(x+1.f,float(x));
            const float maxY=columns<128 ? y+1.f : std::nextafter(y+1.f,float(y));
            for (int k=0,row=0; k<slots; ++row) {
                const float sy=std::min(maxY,y+(row+.5f)*pitch);
                const int end=std::min(columns,slots-k);
                for (int col=0; col<end; ++col)
                    *dst++={std::min(maxX,x+(col+.5f)*pitch),sy};
                k+=end;
            }
        }
    }

public:
    uint32_t regions() const { return uint32_t(mass_.size()); }
    uint32_t moving() const { return moving_ - sinks_; }
    int side() const { return side_; }
    uint32_t owner(int cell) const { return owner_[cell]; }
    uint32_t firstCell(uint32_t id) const {
        const uint32_t p=cells_[regions_[id].first];
        return (p>>16)*width_+(p&65535u);
    }
    uint32_t area(uint32_t region) const { return regions_[region].count; }
    const std::vector<XY>& sampleDictionary() const { return samples_; }
    uint32_t sampleOffset(uint32_t region) const { return regions_[region].sample; }
    double amount(uint32_t region) const { return mass_[region]; }
    double density(int cell) const {
        const auto id = owner(cell);
        return id == unreachable ? 0. : mass_[id]/regions_[id].count;
    }
    double waitingDensity(int cell) const {
        const auto id=owner(cell);
        return queues_.empty() || id==unreachable ? 0. : queues_[id].held/regions_[id].count;
    }
    double spawned() const { return initial_; }
    double arrived() const { return arrived_; }
    double remaining() const { return remaining_; }
    double sum() const { return std::accumulate(mass_.begin(), mass_.end(), 0.); }

    // rank is the fine-grid path cost. Goals have rank zero. A cut may
    // subdivide an open tile (e.g. keep the original injection zone exact).
    // Build once per topology/direction field, never on an ordinary tick.
    template<bool indexSpawn=false, class IsWall, class Rank, class Cut>
    void build(int w, int h, int side, float unit, IsWall wall, Rank rank, Cut cut,
               bool diagonal=true, double wallQueue=0., double releasePerCell=0.) {
        if (w<1 || h<1 || w>65535 || h>65535 || int64_t(w)*h>16777216 ||
            side<1 || side>64 || !(unit>0))
            throw std::invalid_argument("invalid volume dimensions");
        width_=w; side_=side;
        initial_=arrived_=remaining_=peak_=spawnError_=liveError_=0.; minimumSpeed_=.25;
        const int n=w*h;
        owner_.assign(n,unreachable);
        cells_.clear();
        cells_.reserve(n);
        std::vector<Part> parts;
        parts.reserve(n/(side*side)+1);
        for (int ty=0; ty<h; ty+=side) for (int tx=0; tx<w; tx+=side) {
            int endX=std::min(w,tx+side), endY=std::min(h,ty+side);
            for (int y=ty; y<endY; ++y) for (int x=tx; x<endX; ++x) {
                const int start=y*w+x;
                if (owner_[start]!=unreachable || wall(start)) continue;
                const uint32_t id=uint32_t(parts.size()), first=uint32_t(cells_.size());
                const uint32_t startRank=rank(start);
                const auto zone=cut(start);
                uint32_t low=startRank, high=startRank;
                double total=0;
                owner_[start]=id;
                cells_.push_back(start);
                // Four-connected flood, with no edge between isolated parts of
                // the same tile. A goal is a separate absorbing volume.
                for (size_t k=first; k<cells_.size(); ++k) {
                    const int v=int(cells_[k]), vx=v%w, vy=v/w;
                    const uint32_t d=rank(v);
                    low=std::min(low,d); total+=d;
                    if constexpr (indexSpawn) high=std::max(high,d);
                    if (!d) continue;
                    auto add = [&](int u) {
                        if (owner_[u]!=unreachable || wall(u)) return;
                        const uint32_t du=rank(u);
                        if (!du || (du==unreachable)!=(startRank==unreachable) || cut(u)!=zone) return;
                        owner_[u]=id;
                        cells_.push_back(u);
                    };
                    if (vx>tx) add(v-1);
                    if (vx+1<endX) add(v+1);
                    if (vy>ty) add(v-w);
                    if (vy+1<endY) add(v+w);
                }
                const uint32_t cnt=uint32_t(cells_.size())-first;
                parts.push_back({first,cnt,low,high,total/cnt});
            }
        }

        std::vector<uint32_t> order(parts.size()), remap(parts.size());
        std::iota(order.begin(),order.end(),0u);
        std::sort(order.begin(),order.end(),[&](uint32_t a,uint32_t b) {
            return parts[a].low!=parts[b].low ? parts[a].low<parts[b].low : a<b;
        });
        for (uint32_t i=0;i<order.size();++i) remap[order[i]]=i;
        for (auto& v:owner_) if (v!=unreachable) v=remap[v];
        regions_.resize(parts.size()); links_.resize(parts.size());
        haveThreshold_=false;
        spawnBands_.resize(indexSpawn && side>1 ? parts.size() : 0);
        mass_.assign(parts.size(),0.);
        queues_.assign(wallQueue>0 ? parts.size() : 0,Queue{});
        releasePerCell_=releasePerCell;
        sinks_=moving_=0;
        std::vector<Exit> exits;
        std::vector<double> weights(parts.size(),0.);
        std::vector<uint32_t> seen;
        samples_.clear();
        for (uint32_t i=0;i<order.size();++i) {
            const auto& p=parts[order[i]];
            auto& r=regions_[i];
            r={p.first,p.count,0,0};
            if constexpr (indexSpawn)
                if (side>1) spawnBands_[i]={p.low,p.high,0};
            if (!p.low) ++sinks_;
            if (p.low==unreachable) continue;
            ++moving_;
            if (!p.low) continue;
            exits.clear();
            seen.clear();
            uint32_t boundary=0;
            // Only real open faces can carry flow. Neighbours of strictly
            // lower potential have already been processed in the current tick.
            for (uint32_t j=0; j<p.count; ++j) {
                const int v=int(cells_[p.first+j]), x=v%w;
                const uint32_t d=rank(v);
                auto face=[&](int u) {
                    const uint32_t other=owner_[u];
                    boundary+=other==unreachable;
                    if (other>=i || parts[order[other]].low>=p.low || rank(u)>=d) return;
                    if (!weights[other]) seen.push_back(other);
                    weights[other]+=double(d-rank(u));
                };
                if (x) face(v-1);
                if (x+1<w) face(v+1);
                if (v>=w) face(v-w);
                if (v+w<n) face(v+w);
            }
            // A wide room should not hold up as much traffic as a narrow
            // passage at the same density. Weight queue entry by wall contact
            // per cell. The second area divisor converts mass to density.
            if (!queues_.empty()) queues_[i].capture=wallQueue*boundary/(p.count*p.count);
            // In weighted terrain, both axial neighbours of the cheapest cell
            // can be more expensive than its legal diagonal successor.
            if (seen.empty() && diagonal) for (uint32_t j=0; j<p.count; ++j) {
                const int v=int(cells_[p.first+j]), x=v%w;
                if (rank(v)!=p.low) continue;
                for (int dx:{-1,1}) for (int dy:{-w,w}) {
                    if (x+dx<0 || x+dx>=w || v+dy<0 || v+dy>=n ||
                        wall(v+dx) || wall(v+dy)) continue;
                    const int u=v+dx+dy;
                    if (owner_[u]==unreachable || rank(u)>=p.low) continue;
                    const auto other=owner_[u];
                    if (!weights[other]) seen.push_back(other);
                    weights[other]+=double(p.low-rank(u));
                }
            }
            for (auto to:seen) { exits.push_back({to,weights[to]}); weights[to]=0; }
            if (exits.empty()) throw std::logic_error("reachable region without a downhill exit");
            auto best=[](const Exit& a,const Exit& b) {
                return a.weight!=b.weight ? a.weight>b.weight : a.to<b.to;
            };
            std::partial_sort(exits.begin(),exits.begin()+std::min<size_t>(2,exits.size()),exits.end(),best);
            auto a=exits[0], b=exits.size()>1 ? exits[1] : Exit{a.to,0.};
            double fraction=b.weight/(a.weight+b.weight);
            const double downstream=parts[order[a.to]].mean*(1.-fraction)
                                   +parts[order[b.to]].mean*fraction;
            float length=std::max(1.f,float((p.mean-downstream)/unit));
            links_[i]={a.to,b.to,1.f/length,float(fraction),.075f/float(p.count)};
        }
        // Stable sampling order. One cached point per cell would need tens
        // of MB, so cache only the leading fraction used by the preview.
        samples_.reserve(cells_.size()<=262144 ? cells_.size()
                           : std::min(cells_.size(),cells_.size()/12+4*regions_.size()));
        for (uint32_t i=0;i<regions_.size();++i) {
            auto& r=regions_[i];
            uint32_t* base=cells_.data()+r.first;
            for (uint32_t j=r.count; j>1; --j) {
                uint32_t k=uint32_t((uint64_t(mix(r.first+j))*j)>>32);
                std::swap(base[j-1],base[k]);
            }
            // Small maps fit the whole set of cell centers in a few MB.
            // For large maps keep only the commonly used prefixes.
            r.cached=cells_.size()<=262144 ? r.count : std::min(r.count,3u+(r.count+11)/12);
            r.sample=uint32_t(samples_.size());
            for (uint32_t j=0;j<r.count;++j) {
                const uint32_t v=base[j], x=v%w, y=v/w;
                base[j]=(y<<16)|x;
                if (j<r.cached) samples_.push_back({float(x)+.5f,float(y)+.5f});
            }
        }
    }

    // The finite-volume flux is proportional to density/(1+drag*density).
    // Set a minimum moving fraction for games that require a bounded slowdown.
    void congestion(double drag,double minimum) {
        minimumSpeed_=minimum;
        for (uint32_t i=sinks_;i<moving_;++i) links_[i].drag=float(drag/regions_[i].count);
    }
    void clear() {
        initial_=arrived_=remaining_=peak_=spawnError_=liveError_=0.;
        std::fill(mass_.begin(),mass_.end(),0.);
        for (auto& q:queues_) q.held=0.;
    }
    void add(uint32_t id,double m) {
        if (!m) return;
        mass_[id]+=m;
        deposit(m);
    }
    // Sinks and unreachable components are outside [sinks_,moving_).
    // Only a region spanning the threshold needs its individual costs read.
    // The map topology owns this cache, so clear() preserves it, build() does not.
    bool spawnUniform(double amount,uint32_t threshold,const std::vector<uint32_t>& cost) {
        if (sinks_==moving_) return false;
        if (spawnBands_.empty()) {
            // With one cell per region an extra index would waste memory.
            uint32_t count=0;
            auto selected=[&](uint32_t d) { return d && d!=unreachable && d>=threshold; };
            for (auto d:cost) count+=selected(d);
            if (!count) return false;
            const double per=amount/count;
            for (size_t v=0;v<cost.size();++v)
                if (selected(cost[v])) mass_[owner_[v]]+=per;
        } else {
            if (!haveThreshold_ || lastThreshold_!=threshold) {
                eligibleCount_=0;
                for (uint32_t i=sinks_;i<moving_;++i) {
                    auto& b=spawnBands_[i];
                    const auto& r=regions_[i];
                    if (b.low>=threshold) b.selected=r.count;
                    else if (b.high<threshold) b.selected=0;
                    else {
                        b.selected=0;
                        for (uint32_t j=0;j<r.count;++j) {
                            const uint32_t p=cells_[r.first+j];
                            b.selected+=cost[(p>>16)*width_+(p&65535u)]>=threshold;
                        }
                    }
                    eligibleCount_+=b.selected;
                }
                lastThreshold_=threshold;
                haveThreshold_=true;
            }
            if (!eligibleCount_) return false;
            const double per=amount/eligibleCount_;
            for (uint32_t i=sinks_;i<moving_;++i) mass_[i]+=per*spawnBands_[i].selected;
        }
        deposit(amount);
        return true;
    }
    void transfer(uint32_t id,double m,double waiting) {
        add(id,m);
        if (!queues_.empty() && id>=sinks_) queues_[id].held+=std::min(m,waiting);
    }
    void restoreTotals(double spawned,double arrived) {
        // add()/transfer() has already credited the rebuilt volumes. Preserve
        // that balance even when spawned and arrived round to the same value.
        initial_=spawned;
        spawnError_=0.;
        arrived_=arrived;
    }

    void step(double speed) {
        double reached=0.;
        for (uint32_t i=0;i<sinks_;++i) { reached+=mass_[i]; mass_[i]=0.; }
        if (reached>0.) {
            accumulate(remaining_,liveError_,-reached);
            // Recount after a 1024-fold drop to recover low bits lost while
            // draining a large balance. Reads stay O(1), and an empty field
            // does not repeatedly scan the grid. Include stranded regions.
            if (remaining_<=peak_/1024.) {
                peak_=remaining_=sum();
                liveError_=0.;
            }
            // Use the smaller quantity directly at each end of the run.
            const double progress=remaining_<=initial_*.5 ? initial_-remaining_ : arrived_+reached;
            arrived_=std::clamp(progress,arrived_,initial_);
        }
        if (queues_.empty()) integrate<false>(speed);
        else integrate<true>(speed);
    }

private:
    // Integration has a fixed traversal order and uses no scratch allocations.
    // Sending to a lower index cannot cascade across two regions in one tick.
    template<bool queued>
    void integrate(double speed) {
        const double retained=std::max(0.,1.-speed*releasePerCell_);
        for (uint32_t i=sinks_;i<moving_;++i) {
            const auto& link=links_[i];
            const double m=mass_[i];
            double held=0.;
            if constexpr (queued) held=std::min(m,queues_[i].held*retained);
            const double active=m-held;
            const double slowdown=std::max(minimumSpeed_,1./(1.+active*link.drag));
            double flux=active*speed*link.rate*slowdown;
            if constexpr (queued) {
                // Held traffic stays part of the volume's mass. Only the
                // portion that really departed is subtracted below.
                const double waiting=flux*std::min(.98,queues_[i].capture*active);
                queues_[i].held=held+waiting;
                flux-=waiting;
            }
            const double second=flux*link.split;
            mass_[i]=m-flux;
            mass_[link.a]+=flux-second;
            mass_[link.b]+=second;
        }
    }

    template<class Write>
    uint32_t distributeSamples(uint32_t cap,Write write) const {
        const double total=remaining();
        const uint32_t n=uint32_t(std::min(double(cap),total+.5));
        if (!n) return 0;
        const double scale=double(n)/total;
        double prefix=0.;
        uint32_t drawn=0;
        for (uint32_t i=0;i<mass_.size();++i) {
            prefix+=mass_[i];
            const uint32_t next=uint32_t(std::min(double(n),prefix*scale+.5));
            if (next==drawn) continue;
            write(i,drawn,next-drawn);
            drawn=next;
        }
        return drawn;
    }

public:
    template<class Point>
    uint32_t sample(Point* out,uint32_t cap) const {
        static_assert(sizeof(Point)==sizeof(XY),"points must be pairs of floats");
        return distributeSamples(cap,[&](uint32_t i,uint32_t start,uint32_t count) {
            emit(regions_[i],out+start,count);
        });
    }

    // Lossless independent snapshots. Positive counts refer to the first
    // points in a fixed region prefix. Negative counts carry the entire
    // region literally, including crowded cells with subcell coordinates.
    // Caller provides one run per region and room for cap literals.
    template<class Point>
    uint32_t sampleRuns(int32_t* runs,Point* extra,uint32_t cap,uint32_t& literals) const {
        static_assert(sizeof(Point)==sizeof(XY),"points must be pairs of floats");
        literals=0;
        std::fill_n(runs,regions_.size(),0);
        return distributeSamples(cap,[&](uint32_t i,uint32_t,uint32_t count) {
            const auto& r=regions_[i];
            if (count<=r.cached) runs[i]=int32_t(count);
            else {
                runs[i]=-int32_t(count);
                emit(r,extra+literals,count);
                literals+=count;
            }
        });
    }
};

} // namespace cfx_cpu
