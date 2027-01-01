#pragma once
#include "cfx_nav.h"
#include <algorithm>
#include <cstdint>
#include <vector>

namespace cfx_cpu {

// Exact reverse shortest paths for uniform 10/14 grids. A run is a maximal
// horizontal interval of walkable cells. Its labels are always closed under
// horizontal movement before it may send a wave to either neighbouring row.
//
// Every candidate is an actual path. At convergence all legal edges satisfy
// the shortest-path inequalities. With all goals at zero this determines the
// distances uniquely, including unreachable components. Choose parents only
// after convergence so queue order never affects the published field.
//
// All state below is per solve. The not-yet-published next[] array holds six
// words per run until the final pass. No allocations or hidden worker threads.
class SpanField {
    static constexpr uint32_t none=CFX_NAV_NONE, idle=none-1;
    enum Word : uint32_t { lo, hi, above, below, sender, link, words };
    enum Phase { Scan, Join, SeedRight, SeedLeft, Direct, Sweep, Take, Visit, Cross, Left, Right, Orient };
    Phase phase_=Scan;
    uint32_t used_=0, head_=none, tail_=none, current_=none, other_=none;
    uint32_t cell_=0, start_=none, end_=0, cursor_=0, fuel_=0;
    uint32_t step_=10, diagonal_=14;
    bool seeded_=false, down_=false, changed_=false, open_=true;

    void enqueue(uint32_t* runs,uint32_t id,uint32_t source) {
        auto* run=runs+id;
        if (run[link]!=idle) {
            if (run[sender]!=source) run[sender]=none;
            return;
        }
        run[sender]=source;
        run[link]=none;
        if (head_==none) head_=id;
        else runs[tail_+link]=id;
        tail_=id;
    }

    // A completed propagation leaves all queue links idle. A synchronous
    // retarget on unchanged terrain can therefore reuse the run geometry.
    // Find the unique interval containing each already validated open goal.
    void reseed(uint32_t* runs,uint32_t size,const std::vector<uint32_t>& goals) {
        used_=size;
        open_=false;
        for (auto g:goals) {
            uint32_t a=0,b=used_/words;
            while (a<b) {
                const uint32_t mid=(a+b)/2;
                if (runs[mid*words+hi]<=g) a=mid+1;
                else b=mid;
            }
            enqueue(runs,a*words,none);
        }
        current_=head_;
        cursor_=runs[current_+lo];
        phase_=SeedRight;
    }

    template<bool checkWeight>
    bool scan(uint32_t& budget,uint32_t w,uint32_t n,const uint8_t* tiles,
              const uint32_t* dist,uint32_t* runs,uint32_t weight) {
        const uint32_t stop=cell_+std::min(n-cell_,budget);
        budget-=stop-cell_;
        while (cell_<stop) {
            const uint32_t rowEnd=cell_-cell_%w+w;
            const uint32_t limit=std::min(rowEnd,stop);
            while (cell_<limit) {
                while (cell_<limit && !tiles[cell_]) { ++cell_; open_=false; }
                if (cell_==limit) break;
                if (start_==none) start_=cell_;
                while (cell_<limit && tiles[cell_]) {
                    if (checkWeight && tiles[cell_]!=weight) return false;
                    seeded_|=dist[cell_]==0;
                    ++cell_;
                }
                // A slice can stop in the middle of an open run. Do not skip
                // its terminator on the next call, even if that cell is a wall.
                if (cell_==limit && cell_<rowEnd && tiles[cell_]) break;
                if (used_+words>n) return false;
                auto* r=runs+used_;
                r[lo]=start_; r[hi]=cell_;
                r[above]=r[below]=r[sender]=none; r[link]=idle;
                if (seeded_) enqueue(runs,used_,none);
                used_+=words;
                start_=none;
                seeded_=false;
            }
        }
        if (cell_==n) {
            current_=other_=0;
            phase_=Join;
        }
        return true;
    }

    // Merge sorted intervals, shifting the upper row down by one line.
    // Neighbours of a run are consecutive, so two first links suffice.
    void join(uint32_t& budget,uint32_t w,uint32_t* runs) {
        while (current_<used_ && other_<used_) {
            if (!budget) return;
            --budget;
            auto* a=runs+current_;
            auto* b=runs+other_;
            if (a[lo]+w<b[hi] && b[lo]<a[hi]+w) {
                if (a[below]==none) a[below]=other_;
                if (b[above]==none) b[above]=current_;
            }
            if (a[hi]+w<=b[hi]) current_+=words;
            if (b[hi]<=a[hi]+w) other_+=words;
        }
        current_=head_;
        cursor_=runs[head_+lo];
        phase_=SeedRight;
    }

    // A pair of linear sweeps handles any number of goals in a single run.
    void seed(uint32_t& budget,uint32_t* d,const uint32_t* runs) {
        while (current_!=none) {
            const auto* r=runs+current_;
            if (phase_==SeedRight) {
                const uint32_t end=cursor_+std::min(budget,r[hi]-cursor_);
                budget-=end-cursor_;
                for (;cursor_<end;++cursor_)
                    if (cursor_>r[lo] && d[cursor_-1]!=none)
                        d[cursor_]=std::min(d[cursor_],d[cursor_-1]+step_);
                if (cursor_!=r[hi]) return;
                phase_=SeedLeft;
            }
            const uint32_t begin=cursor_-std::min(budget,cursor_-r[lo]);
            budget-=cursor_-begin;
            while (cursor_>begin) {
                --cursor_;
                if (cursor_+1<r[hi] && d[cursor_+1]!=none)
                    d[cursor_]=std::min(d[cursor_],d[cursor_+1]+step_);
            }
            if (cursor_!=r[lo]) return;
            current_=r[link];
            if (current_!=none) cursor_=runs[current_+lo];
            phase_=SeedRight;
        }
        phase_=Take;
    }

    // The source has no infinite labels. Adjacent labels differ by at most
    // one straight step.
    // Within the overlap any horizontal steps after crossing can be moved
    // before crossing at no extra cost. A straight edge and the two legal
    // diagonals therefore suffice. Outside the overlap extend the endpoints.
    // Slice boundaries must not be mistaken for actual obstacle corners.
    template<bool diagonal>
    bool cross(uint32_t* dest,const uint32_t* src,int length,bool atLeft,bool atRight) const {
        uint32_t diff=0;
        if (!diagonal) {
            for (int i=0;i<length;++i) {
                const uint32_t v=std::min(dest[i],src[i]+step_);
                diff|=v^dest[i]; dest[i]=v;
            }
        } else {
            if (atLeft) {
                uint32_t v=src[0]+step_;
                if (length>1 || !atRight) v=std::min(v,src[1]+diagonal_);
                if (v<dest[0]) { dest[0]=v; diff=1; }
            }
            if (atRight && (length>1 || !atLeft)) {
                const int i=length-1;
                const uint32_t v=std::min(src[i]+step_,src[i-1]+diagonal_);
                if (v<dest[i]) { dest[i]=v; diff=1; }
            }
            const int end=length-int(atRight);
            for (int i=int(atLeft);i<end;++i) {
                const uint32_t v=std::min(dest[i],std::min(src[i]+step_,std::min(src[i-1],src[i+1])+diagonal_));
                diff|=v^dest[i]; dest[i]=v;
            }
        }
        return diff!=0;
    }

    // Empty rectangle with one goal. Straight and diagonal steps may be
    // permuted; take the smallest ID among those preserving the exact cost.
    template<bool diagonal>
    void direct(uint32_t& budget,uint32_t w,uint32_t n,uint32_t goal,
                uint32_t* dist,uint32_t* next,uint8_t* direction) {
        const uint32_t stop=cell_+std::min(n-cell_,budget);
        budget-=stop-cell_;
        const int gx=int(goal%w), gy=int(goal/w);
        while (cell_<stop) {
            const uint32_t row=cell_-cell_%w, end=std::min(stop,row+w);
            const int dy=gy-int(row/w), sy=(dy>0)-(dy<0);
            const uint32_t ay=uint32_t(dy*sy);
            for (uint32_t i=cell_;i<end;++i) {
                const int dx=gx-int(i-row), sx=(dx>0)-(dx<0);
                const uint32_t ax=uint32_t(dx*sx);
                const uint32_t both=diagonal ? std::min(ax,ay) : 0;
                const int x=diagonal ? sx*int(ax>=ay || sx<0) : sx*int(sy>=0);
                const int y=diagonal ? sy*int(ay>=ax || sy<0) : sy*int(!sx || sy<0);
                dist[i]=step_*(ax+ay-2*both)+diagonal_*both;
                next[i]=uint32_t(int(i)+x+y*int(w));
                direction[i]=uint8_t(4+x+3*y);
            }
            cell_=end;
        }
    }

    // With no walls a shortest path to every source is monotone in y.
    // Visit every row once in each direction regardless of the goal count.
    template<bool diagonal>
    void sweep(uint32_t& budget,uint32_t w,uint32_t n,uint32_t* d) {
        while (budget) {
            const uint32_t x=cell_%w;
            const uint32_t count=std::min(w-x,budget);
            const uint32_t from=down_ ? cell_-w : cell_+w;
            if (d[from]!=none)
                cross<diagonal>(d+cell_,d+from,int(count),x==0,x+count==w);
            budget-=count;
            cell_+=count;
            if (x+count!=w) return;
            if (down_ && cell_==n) down_=false;
            if (!down_) {
                if (cell_==w) { phase_=Orient; cell_=0; return; }
                cell_-=2*w;
            }
        }
    }

    // The old run is closed under horizontal movement. Along a tail, the
    // candidate increases by one full step per cell, so once it loses it
    // cannot win again. An improvement at the far end implies every label
    // in between improves too. Fill long such tails without a dependency
    // between successive cells, respecting the current slice boundary.
    template<bool left>
    bool extend(uint32_t& budget,uint32_t* d,uint32_t boundary) {
        const uint32_t length=left ? cursor_-boundary : boundary-cursor_;
        const uint32_t count=std::min(budget,length);
        if (!count) return length==0;
        const uint32_t source=left ? cursor_ : cursor_-1, start=d[source];
        const uint32_t last=left ? source-count : source+count;
        if (count>=16 && d[last]>start+step_*count) {
            const auto first=left ? last : cursor_;
            for (uint32_t i=0;i<count;++i)
                d[first+i]=start+step_*(left ? count-i : i+1);
            cursor_=left ? cursor_-count : cursor_+count;
            budget-=count;
        } else {
            uint32_t label=start;
            for (uint32_t i=0;i<count;++i) {
                --budget;
                label+=step_;
                auto& target=d[left ? cursor_-1 : cursor_];
                if (target<=label) return true;
                target=label;
                cursor_=left ? cursor_-1 : cursor_+1;
            }
        }
        return count==length;
    }

    template<bool diagonal>
    void propagate(uint32_t& budget,uint32_t w,uint32_t* d,uint32_t* runs) {
        while (budget) {
            if (phase_==Take) {
                if (head_==none) { phase_=Orient; cell_=0; return; }
                --budget;
                current_=head_;
                head_=runs[current_+link];
                runs[current_+link]=idle;
                other_=runs[current_+above];
                down_=false;
                phase_=Visit;
                continue;
            }
            const auto* a=runs+current_;
            // Use signed differences for the row offsets. Cells fit in 24 bits.
            const int offset=down_ ? int(w) : -int(w);
            if (phase_==Visit) {
                if (other_>=used_ || int(runs[other_+lo])>=int(a[hi])+offset) {
                    if (down_) phase_=Take;
                    else { down_=true; other_=a[below]; }
                    continue;
                }
                // Returning to the only sender cannot help it: that excursion
                // can be replaced by a horizontal walk entirely in the sender.
                if (other_==a[sender]) { --budget; other_+=words; continue; }
                const auto* b=runs+other_;
                cursor_=start_=std::max(b[lo],uint32_t(int(a[lo])+offset));
                end_=std::min(b[hi],uint32_t(int(a[hi])+offset));
                changed_=false;
                phase_=Cross;
            }
            if (phase_==Cross) {
                const uint32_t count=std::min(budget,end_-cursor_);
                changed_|=cross<diagonal>(d+cursor_,d+(int(cursor_)-offset),int(count),
                                          cursor_==start_,cursor_+count==end_);
                budget-=count;
                cursor_+=count;
                if (cursor_!=end_) return;
                if (!changed_) { phase_=Visit; other_+=words; continue; }
                cursor_=start_;
                phase_=Left;
            }
            const auto* b=runs+other_;
            if (phase_==Left) {
                if (!extend<true>(budget,d,b[lo])) return;
                cursor_=end_;
                phase_=Right;
            }
            if (!extend<false>(budget,d,b[hi])) return;
            enqueue(runs,other_,current_);
            other_+=words;
            phase_=Visit;
        }
    }

    // An interior cell has all eight neighbours in bounds. A reachable
    // cell's cardinal neighbour is walkable iff its distance is finite.
    // Use a single 32-bit candidate: a 24-bit cell ID (the API limit) with
    // the direction in the high byte. The last valid choice wins, so visit
    // neighbours in reverse ID order. All finite distances are even and
    // below 2^24 * 210. Subtraction at a goal or at infinity cannot match.
    // Keeping the loop independent lets compilers vectorize without an ISA
    // requirement. Border cells and short time slices use the scalar walk.
    template<bool diagonal>
    void interior(const uint32_t* d,uint32_t* next,uint8_t* direction,
                  uint32_t w,uint32_t begin,uint32_t end) const {
        constexpr uint32_t tag=1u<<24;
        const uint32_t straight=step_, slope=diagonal_;
        const auto* row=d+begin;
        const auto* upper=row-w;
        const auto* lower=row+w;
        const int length=int(end-begin);
        next+=begin;
        direction+=begin;
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC ivdep
#endif
        for (int i=0;i<length;++i) {
            const uint32_t v=begin+uint32_t(i);
            const uint32_t g=row[i], a=g-straight, b=g-slope;
            const uint32_t l=row[i-1], r=row[i+1], u=upper[i], z=lower[i];
            uint32_t choice=4*tag;
            if (diagonal && ((r!=none)&(z!=none)&(lower[i+1]==b))) choice=8*tag+w+1;
            if (z==a) choice=7*tag+w;
            if (diagonal && ((l!=none)&(z!=none)&(lower[i-1]==b))) choice=6*tag+w-1;
            if (r==a) choice=5*tag+1;
            if (l==a) choice=3*tag-1;
            if (diagonal && ((r!=none)&(u!=none)&(upper[i+1]==b))) choice=2*tag-w+1;
            if (u==a) choice=tag-w;
            if (diagonal && ((l!=none)&(u!=none)&(upper[i-1]==b))) choice=0u-w-1;
            choice+=v;
            next[i]=g==none ? none : choice&(tag-1);
            direction[i]=uint8_t(choice>>24);
        }
    }

    template<bool diagonal>
    void orient(uint32_t& budget,uint32_t w,uint32_t n,const uint32_t* d,
                uint32_t* next,uint8_t* direction) {
        const uint32_t stop=cell_+std::min(n-cell_,budget);
        budget-=stop-cell_;
        while (cell_<stop) {
            const uint32_t row=cell_-cell_%w, end=std::min(stop,row+w);
            const bool up=row!=0, down=row+w<n;
            const uint32_t innerEnd=std::min(end,row+w-1);
            for (uint32_t v=cell_;v<end;++v) {
                if (up && down && v>row && v+32<=innerEnd) {
                    interior<diagonal>(d,next,direction,w,v,innerEnd);
                    v=innerEnd-1;
                    continue;
                }
                const uint32_t g=d[v];
                if (g==none) { next[v]=none; direction[v]=4; continue; }
                const bool l=v>row && d[v-1]!=none, r=v+1<row+w && d[v+1]!=none;
                uint32_t parent=v;
                uint8_t code=4;
                if (diagonal && up && l && d[v-w]!=none && d[v-w-1]==g-diagonal_) { parent=v-w-1; code=0; }
                else if (up && d[v-w]==g-step_) { parent=v-w; code=1; }
                else if (diagonal && up && r && d[v-w]!=none && d[v-w+1]==g-diagonal_) { parent=v-w+1; code=2; }
                else if (l && d[v-1]==g-step_) { parent=v-1; code=3; }
                else if (r && d[v+1]==g-step_) { parent=v+1; code=5; }
                else if (diagonal && down && l && d[v+w]!=none && d[v+w-1]==g-diagonal_) { parent=v+w-1; code=6; }
                else if (down && d[v+w]==g-step_) { parent=v+w; code=7; }
                else if (diagonal && down && r && d[v+w]!=none && d[v+w+1]==g-diagonal_) { parent=v+w+1; code=8; }
                next[v]=parent;
                direction[v]=code;
            }
            cell_=end;
        }
    }

public:
    enum Result { More, Ready, Fallback };

    // d[] starts at infinity except for the already validated zero-cost goals.
    // Very fragmented maps and excessive re-visits use the bounded Dial solver.
    Result pump(uint32_t& budget,uint32_t w,uint32_t n,bool diagonal,
                const std::vector<uint32_t>& goals,uint32_t weight,const uint8_t* tiles,
                uint32_t* d,uint32_t* next,uint8_t* direction,std::vector<uint32_t>* index) {
        const uint32_t goal=goals.size()==1 ? goals[0] : none;
        auto* runs=index && index->size()>=words ? index->data() : next;
        if (phase_==Scan) {
            if (weight) { step_=10*weight; diagonal_=14*weight; }
            if (index && index->size()>=words) {
                reseed(runs,uint32_t(index->size()),goals);
            } else if (index && !index->empty() && goal!=none) {
                phase_=Direct;
            } else {
                if (weight) {
                    if (!scan<true>(budget,w,n,tiles,d,runs,weight)) return Fallback;
                } else if (!scan<false>(budget,w,n,tiles,d,runs,0)) return Fallback;
                if (phase_==Scan) return More;
                if (open_ && index) index->resize(1); // open rectangle marker
                if (open_ && goal!=none) { phase_=Direct; cell_=0; }
            }
            fuel_=8*n;
        }
        if (phase_==Direct) {
            if (diagonal) direct<true>(budget,w,n,goal,d,next,direction);
            else direct<false>(budget,w,n,goal,d,next,direction);
            return cell_==n ? Ready : More;
        }
        if (phase_==Join) {
            join(budget,w,runs);
            if (phase_==Join) return More;
        }
        if (phase_==SeedRight || phase_==SeedLeft) {
            seed(budget,d,runs);
            if (phase_==SeedRight || phase_==SeedLeft) return More;
            if (open_) {
                down_=true;
                phase_=n==w ? Orient : Sweep;
                cell_=n==w ? 0 : w;
            }
        }
        if (phase_==Sweep) {
            if (diagonal) sweep<true>(budget,w,n,d);
            else sweep<false>(budget,w,n,d);
            if (phase_==Sweep) return More;
        }
        if (phase_!=Orient) {
            const uint32_t available=std::min(budget,fuel_);
            uint32_t left=available;
            if (diagonal) propagate<true>(left,w,d,runs);
            else propagate<false>(left,w,d,runs);
            budget-=available-left;
            fuel_-=available-left;
            if (phase_!=Orient) return fuel_ ? More : Fallback;
            if (index && index->empty()) index->assign(runs,runs+used_);
        }
        if (diagonal) orient<true>(budget,w,n,d,next,direction);
        else orient<false>(budget,w,n,d,next,direction);
        return cell_==n ? Ready : More;
    }
};
} // namespace cfx_cpu
