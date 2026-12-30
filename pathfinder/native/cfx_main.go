// CFX-Nav 联合服务：cgo 绑定 C++ 计算核心 + 确定性基准 harness + SSE 流式展示服务
// 联合文件：cfx_core.cpp（计算核心，cgo 自动编译同目录 .cpp 并链接）
//
// 用法：
//
//	go run . -bench                    # 四场景 × 三模式 A/B 基准（JSON 逐行输出）
//	go run . -serve :8937              # 展示服务：/ UI、/stream SSE、/api/* 控制
package main

/*
#cgo CXXFLAGS: -O3 -std=c++17 -fopenmp
#cgo amd64 CXXFLAGS: -march=x86-64-v3
#cgo LDFLAGS: -fopenmp
#include <stdint.h>
#include <stdlib.h>
void* cfx_create(int w,int h);
void  cfx_destroy(void*);
void  cfx_seed(void*, uint32_t);
int   cfx_get_width(void*);
int   cfx_get_height(void*);
int   cfx_scenario(void*, const char*);
void  cfx_clear_agents(void*);
int   cfx_spawn(void*, float x,float y,int field);
int   cfx_spawn_mass(void*, int n);
void  cfx_set_goal(void*, int field,int x,int y);
void  cfx_agent_set_field(void*, int agentId,int field);
void  cfx_set_blocked(void*, int x,int y,int b);
void  cfx_set_blocked_brush(void*, int cx, int cy, int rad, int b);
void  cfx_set_flag(void*, const char*, int);
void  cfx_step(void*, float dtMs);
int   cfx_agent_count(void*);
int   cfx_copy_positions(void*, float* pos, uint8_t* st, int cap);
int   cfx_map_bitmap(void*, uint8_t* out);
int   cfx_field_heat(void*, int field, uint8_t* out);
int   cfx_corridors(void*, int field, int32_t* out, int cap);
int   cfx_stats(void*, char* buf, int cap);
int   cfx_debug_agents(void*, float* out, int cap);
int   cfx_debug_corr(void*, int ci, float* out);
void  cfx_extents_enable(void*, int);
int   cfx_extents_is_enabled(void*);
int   cfx_extents_set_agent_size(void*, int, float, float);
int   cfx_extents_get_agent_size(void*, int, float*, float*, float*);
int   cfx_extents_can_pass(void*, int, int, int);
int   cfx_extents_can_pass_cell(void*, int, int);
uint8_t cfx_extents_calc_min_clearance(float, float);
*/
import "C"

import (
	_ "embed"
	"encoding/base64"
	"encoding/binary"
	"encoding/json"
	"flag"
	"fmt"
	"log"
	"math"
	"net/http"
	"os"
	"sort"
	"strconv"
	"strings"
	"sync"
	"time"
	"unsafe"
)

const (
	gridW     = 96
	gridH     = 54
	maxAgents = 130000
)

//go:embed ui.html
var uiHTML []byte

/* ==================== cgo 薄封装 ==================== */

type Sim struct {
	p      unsafe.Pointer
	posBuf []float32
	stBuf  []byte
}

func NewSim() *Sim {
	return &Sim{
		p:      C.cfx_create(gridW, gridH),
		posBuf: make([]float32, 4000),
		stBuf:  make([]byte, 2000),
	}
}
func (s *Sim) Close()        { C.cfx_destroy(s.p) }
func (s *Sim) Seed(v uint32) { C.cfx_seed(s.p, C.uint32_t(v)) }
func (s *Sim) Scenario(name string) int {
	cs := C.CString(name)
	defer C.free(unsafe.Pointer(cs))
	return int(C.cfx_scenario(s.p, cs))
}
func (s *Sim) SetFlag(k string, v int) {
	cs := C.CString(k)
	defer C.free(unsafe.Pointer(cs))
	C.cfx_set_flag(s.p, cs, C.int(v))
}
func (s *Sim) Step(dt float32)     { C.cfx_step(s.p, C.float(dt)) }
func (s *Sim) SpawnMass(n int) int { return int(C.cfx_spawn_mass(s.p, C.int(n))) }
func (s *Sim) ClearAgents()        { C.cfx_clear_agents(s.p) }
func (s *Sim) SetBlocked(x, y, b int) {
	C.cfx_set_blocked(s.p, C.int(x), C.int(y), C.int(b))
}
func (s *Sim) SetBlockedBrush(cx, cy, rad, b int) {
	C.cfx_set_blocked_brush(s.p, C.int(cx), C.int(cy), C.int(rad), C.int(b))
}

func (s *Sim) Stats() map[string]any {
	buf := make([]byte, 1024)
	n := int(C.cfx_stats(s.p, (*C.char)(unsafe.Pointer(&buf[0])), C.int(len(buf))))
	if n < 0 {
		n = 0 // snprintf 负值=编码错误，防御归零
	}
	if n >= len(buf) {
		n = len(buf) - 1 // snprintf 返回「应写长度」：n==cap 时 NUL 已占末位、n>cap 时写入被截断，两种情况都必须剔除 NUL 防切片越界/畸形 JSON
	}
	var m map[string]any
	if err := json.Unmarshal(buf[:n], &m); err != nil {
		log.Printf("cfx_stats JSON 解析失败(n=%d): %v", n, err) // 禁止静默吞错：至少留痕
	}
	return m
}

// Positions 返回扁平 [x0,y0,x1,y1,...] 与状态字节（持久切片复用，彻底消灭 GC 堆分配）
func (s *Sim) Positions() ([]float32, []byte) {
	cnt := int(C.cfx_agent_count(s.p))
	if cnt < 1 {
		return nil, nil
	}
	if cnt > maxAgents {
		cnt = maxAgents
	}
	if len(s.posBuf) < cnt*2 {
		s.posBuf = make([]float32, cnt*2+1000)
	}
	if len(s.stBuf) < cnt {
		s.stBuf = make([]byte, cnt+500)
	}
	n := int(C.cfx_copy_positions(s.p, (*C.float)(unsafe.Pointer(&s.posBuf[0])), (*C.uint8_t)(&s.stBuf[0]), C.int(cnt)))
	return s.posBuf[:n*2], s.stBuf[:n]
}

func (s *Sim) Width() int  { return int(C.cfx_get_width(s.p)) }
func (s *Sim) Height() int { return int(C.cfx_get_height(s.p)) }

func (s *Sim) MapBitmap() []byte {
	w, h := s.Width(), s.Height()
	out := make([]byte, w*h)
	C.cfx_map_bitmap(s.p, (*C.uint8_t)(&out[0]))
	return out
}
func (s *Sim) Heat() []byte {
	w, h := s.Width(), s.Height()
	out := make([]byte, w*h)
	C.cfx_field_heat(s.p, 0, (*C.uint8_t)(&out[0]))
	return out
}
func (s *Sim) Corridors() []int32 {
	out := make([]int32, 2048*6)
	n := int(C.cfx_corridors(s.p, 0, (*C.int32_t)(&out[0]), 2048))
	return out[:n*6]
}

/* ==================== 基准 harness（确定性，等价 JS __benchDrive） ==================== */

type BenchResult struct {
	Scenario string  `json:"scenario"`
	Mode     string  `json:"mode"`
	Agents   int     `json:"agents"`
	CSR      float64 `json:"csr"`
	Arrived  int     `json:"arrived"`
	Lost     int     `json:"lost"`
	Alive    int     `json:"alive"`
	Stuck    int     `json:"stuck"`
	Stretch  float64 `json:"stretch"`
	Makespan int     `json:"makespan"`
	OpsField int64   `json:"opsField"`
	OpsSep   int64   `json:"opsSep"`
	OpsCorr  int64   `json:"opsCorr"`
	CorrN    int     `json:"corrN"`
	AvgMs    float64 `json:"avgMs"`
	P50Ms    float64 `json:"p50Ms"`
	P95Ms    float64 `json:"p95Ms"`
	MaxMs    float64 `json:"maxMs"`
	WallSec  float64 `json:"wallSec"`
}

func f64(m map[string]any, k string) float64 {
	if v, ok := m[k].(float64); ok {
		return v
	}
	return 0
}

func benchOne(scenario, mode string, horizon, seed int) BenchResult {
	sim := NewSim()
	defer sim.Close()
	sim.Seed(uint32(seed))
	switch mode {
	case "flow":
		sim.SetFlag("corr", 0)
	case "classic":
		sim.SetFlag("corr", 1)
		sim.SetFlag("closedq", 0)
	default: // closed
		sim.SetFlag("corr", 1)
		sim.SetFlag("closedq", 1)
	}
	n := sim.Scenario(scenario)

	samples := make([]float64, 0, horizon)
	t0 := time.Now()
	for i := 0; i < horizon; i++ {
		ts := time.Now()
		sim.Step(16.7)
		samples = append(samples, float64(time.Since(ts).Nanoseconds())/1e6)
	}
	wall := time.Since(t0).Seconds()
	sort.Float64s(samples)
	pick := func(q float64) float64 {
		if len(samples) == 0 {
			return 0
		}
		return samples[int(float64(len(samples))*q)%len(samples)]
	}
	st := sim.Stats()
	return BenchResult{
		Scenario: scenario, Mode: mode, Agents: n,
		CSR: f64(st, "csr"), Arrived: int(f64(st, "arrived")), Lost: int(f64(st, "lost")),
		Alive: int(f64(st, "alive")), Stuck: int(f64(st, "stuck")),
		Stretch: f64(st, "stretch"), Makespan: int(f64(st, "makespan")),
		OpsField: int64(f64(st, "opsField")), OpsSep: int64(f64(st, "opsSep")), OpsCorr: int64(f64(st, "opsCorr")),
		CorrN: int(f64(st, "corrN")),
		AvgMs: avg(samples), P50Ms: pick(0.5), P95Ms: pick(0.95), MaxMs: pick(0.999),
		WallSec: math.Round(wall*100) / 100,
	}
}

func avg(v []float64) float64 {
	var s float64
	for _, x := range v {
		s += x
	}
	if len(v) == 0 {
		return 0
	}
	return math.Round(s/float64(len(v))*1000) / 1000
}

func runBench() {
	type scn struct {
		name    string
		horizon int
	}
	scenarios := []scn{{"rooms2k", 3000}, {"open2k", 3000}, {"maze2k", 3000}, {"extreme2k", 6000}}
	modes := []string{"flow", "classic", "closed"}
	fmt.Println("scenario,mode,agents,csr,lost,stuck,stretch,opsSep,opsField,avgMs,p95Ms,wallSec")
	for _, sc := range scenarios {
		for _, m := range modes {
			r := benchOne(sc.name, m, sc.horizon, 777)
			js, _ := json.Marshal(r)
			fmt.Println(string(js))
		}
	}
}

/* ==================== 闭队诊断 ==================== */

func runDiag(scenario string) {
	sim := NewSim()
	defer sim.Close()
	sim.Seed(777)
	sim.SetFlag("corr", 1)
	sim.SetFlag("closedq", 1)
	n := sim.Scenario(scenario)
	buf := make([]float32, maxAgents*5)
	fmt.Printf("scenario=%s agents=%d\n", scenario, n)
	type corrStat struct{ members, minC, maxC int }
	for t := 0; t <= 3000; t++ {
		if t > 0 {
			sim.Step(16.7)
		}
		if t%300 != 0 && t != 2999 {
			continue
		}
		na := int(C.cfx_debug_agents(sim.p, (*C.float)(unsafe.Pointer(&buf[0])), C.int(maxAgents)))
		riders, free := 0, 0
		var costSum, costMax float64
		lowCostRiders := 0 // cost<15 仍存活 = 已到终点附近却不死
		corrs := map[int]*corrStat{}
		for i := 0; i < na; i++ {
			corr := int(buf[i*5+2])
			cost := float64(buf[i*5+3])
			costSum += cost
			if cost > costMax {
				costMax = cost
			}
			if corr >= 0 {
				riders++
				if cost < 15 {
					lowCostRiders++
				}
				cs := corrs[corr]
				if cs == nil {
					cs = &corrStat{minC: 1 << 30}
					corrs[corr] = cs
				}
				cs.members++
			} else {
				free++
			}
		}
		fmt.Printf("t=%4d alive=%4d riders=%4d free=%4d avgCost=%6.1f maxCost=%6.1f lowCostRiders=%3d corrKinds=%d\n",
			t, na, riders, free, costSum/math.Max(1, float64(na)), costMax, lowCostRiders, len(corrs))
	}
	st := sim.Stats()
	js, _ := json.Marshal(st)
	fmt.Println("final:", string(js))
	// 终点存活者分布：打印前 60 个 + 按 cost 分桶
	na := int(C.cfx_debug_agents(sim.p, (*C.float)(unsafe.Pointer(&buf[0])), C.int(maxAgents)))
	buckets := map[int]int{}
	fmt.Println("--- survivors (x,y,corr,cost) first 60 ---")
	for i := 0; i < na; i++ {
		x, y := buf[i*5], buf[i*5+1]
		corr, cost := int(buf[i*5+2]), int(buf[i*5+3])
		buckets[cost/10*10]++
		if i < 60 {
			fmt.Printf("  (%5.1f,%5.1f) corr=%3d cost=%3d\n", x, y, corr, cost)
		}
	}
	fmt.Println("--- cost histogram (bucket: count) ---")
	for b := 0; b <= 100; b += 10 {
		if buckets[b] > 0 {
			fmt.Printf("  cost %3d-%3d: %d\n", b, b+9, buckets[b])
		}
	}
	// 走廊 0 队首状态
	var cb [24]float32
	if int(C.cfx_debug_corr(sim.p, 0, (*C.float)(unsafe.Pointer(&cb[0])))) > 0 {
		fmt.Printf("corr0: bbox=(%d,%d)-(%d,%d) axis=%d dir=%d len=%d w=%d members=%d\n",
			int(cb[0]), int(cb[1]), int(cb[2]), int(cb[3]), int(cb[4]), int(cb[5]), int(cb[6]), int(cb[7]), int(cb[8]))
		for i := 0; i < 5; i++ {
			fmt.Printf("  head%d: prog=%.2f pos=(%.2f,%.2f)\n", i, cb[9+i*3], cb[10+i*3], cb[11+i*3])
		}
	}
	// 队首附近地图与 cost（#=墙 .=开 数字=cost%10）：窗口按实际地图尺寸自适应，锚定终点侧（队首汇聚区）
	bm := sim.MapBitmap()
	hm := sim.Heat()
	w, h := sim.Width(), sim.Height()
	gx1, gy1 := w-1, h/2+9
	if gy1 >= h {
		gy1 = h - 1 // 极矮地图（h<20）防御
	}
	gx0, gy0 := max(0, gx1-15), max(0, gy1-18)
	fmt.Printf("--- map/cost near head (x%d-%d, y%d-%d) ---\n", gx0, gx1, gy0, gy1)
	for y := gy0; y <= gy1; y++ {
		row := ""
		for x := gx0; x <= gx1; x++ {
			v := y*w + x
			if bm[v] != 0 {
				row += "#"
			} else if hm[v] == 255 {
				row += "?"
			} else {
				row += string('0' + rune(int(hm[v])*10/256))
			}
		}
		fmt.Printf("  y=%2d %s\n", y, row)
	}
}

/* ==================== 抖动诊断 ==================== */

// runJitter 逐 tick 以「位置最近邻匹配」（网格哈希，匹配半径 0.5）跟踪个体位移，
// 不依赖 packed 序（到达/死亡导致的索引移位不影响），可跑满全程：
//
//	teleport(>0.5格/tick) 应≈0（仅剩 findOpen 救援跳，个位数）
//	big(0.3~0.5) = 车道切换横向 lerp 瞬态，占比应 <1%
//	tortuosity = 累计路程/净位移，正常 1.1~1.4，乱跳个体 >1.6
//
// 正常逐 tick 位移 ≤0.15 远小于个体间距 ≥0.55，最近邻匹配不会错配。
func runJitter(arg string) {
	scenario, mode := arg, "closed"
	if i := strings.Index(arg, ":"); i >= 0 {
		scenario, mode = arg[:i], arg[i+1:]
	}
	sim := NewSim()
	defer sim.Close()
	sim.Seed(777)
	switch mode {
	case "flow":
		sim.SetFlag("corr", 0)
	case "classic":
		sim.SetFlag("corr", 1)
		sim.SetFlag("closedq", 0)
	default:
		sim.SetFlag("corr", 1)
		sim.SetFlag("closedq", 1)
	}
	n := sim.Scenario(scenario)
	gw, gh := sim.Width(), sim.Height() // 场景会重设地图（mega30x=576×324、ultra600x=2560×1440），禁止沿用 96×54 常量
	buf := make([]float32, maxAgents*5)
	const horizon = 1000
	type dot struct {
		x, y, fx, fy, path, ld float32
		corr                   int8
		tele                   int32
	}
	var prev []dot
	head := make([]int32, gw*gh)
	next := make([]int32, maxAgents)
	matched := make([]bool, maxAgents)
	tele, big, total, riders, riderBig, spike, clampHits, lostTrack := 0, 0, 0, 0, 0, 0, 0, 0
	maxD, dSum := 0.0, 0.0
	for t := 1; t <= horizon; t++ {
		sim.Step(16.7)
		na := int(C.cfx_debug_agents(sim.p, (*C.float)(unsafe.Pointer(&buf[0])), C.int(maxAgents)))
		for i := range head {
			head[i] = -1
		}
		for i := 0; i < na; i++ { // 新帧按格哈希
			gx, gy := int(buf[i*5]), int(buf[i*5+1])
			if gx < 0 || gx >= gw || gy < 0 || gy >= gh {
				clampHits++ // 引擎合法坐标恒在图内：clamp 命中即坐标损坏级 bug 的直接证据
			}
			if gx < 0 { // 边界防御：异常坐标夹取回图内，杜绝 index out of range
				gx = 0
			} else if gx >= gw {
				gx = gw - 1
			}
			if gy < 0 {
				gy = 0
			} else if gy >= gh {
				gy = gh - 1
			}
			c := gy*gw + gx
			next[i] = head[c]
			head[c] = int32(i)
			matched[i] = false
		}
		var cur []dot
		for j := range prev { // 旧点 → 新帧最近邻（限 3×3 格、0.5 内）
			cx, cy := int(prev[j].x), int(prev[j].y)
			best, bd := -1, 0.5
			for dy := -1; dy <= 1; dy++ {
				for dx := -1; dx <= 1; dx++ {
					xx, yy := cx+dx, cy+dy
					if xx < 0 || yy < 0 || xx >= gw || yy >= gh {
						continue
					}
					for k := int(head[yy*gw+xx]); k >= 0; k = int(next[k]) {
						if matched[k] {
							continue
						}
						d := math.Abs(float64(buf[k*5]-prev[j].x)) + math.Abs(float64(buf[k*5+1]-prev[j].y))
						if d < bd {
							bd, best = d, k
						}
					}
				}
			}
			if best < 0 { // 已到达/死亡/或匹配窗外的传送（窗外传送与死亡不可区分，统一计入 lostTrack）
				lostTrack++
				continue
			}
			matched[best] = true
			d := bd
			x, y := buf[best*5], buf[best*5+1]
			c := int8(min(127, buf[best*5+2]))
			total++
			dSum += d
			nd := prev[j]
			nd.x, nd.y, nd.corr = x, y, c
			nd.path = prev[j].path + float32(d)
			nd.tele = prev[j].tele
			if c >= 0 {
				riders++
				if d > 0.3 {
					riderBig++
				}
			}
			if d > maxD {
				maxD = d
			}
			if d > 0.5 { // 匹配半径 bd=0.5 使本分支结构性不可达（保留计数器以显式暴露该事实）；窗外传送经 lostTrack 观察
				tele++
				nd.tele++
			} else if d > 0.3 {
				big++
			}
			/* 加速度尖峰：相邻两帧位移差 >0.05（巡航 0.05~0.075，加速度限幅后单帧
			   速度变化 ≤0.010）——衡量「突然加速/急停」的直接指标 */
			if nd.ld > 0 && prev[j].ld > 0 && prev[j].ld <= 0.5 {
				if math.Abs(d-float64(prev[j].ld)) > 0.05 {
					spike++
				}
			}
			nd.ld = float32(d)
			cur = append(cur, nd)
		}
		for k := 0; k < na; k++ { // 新生个体入列（出生贴终点者随后自然到站）
			if !matched[k] {
				cur = append(cur, dot{x: buf[k*5], y: buf[k*5+1], fx: buf[k*5], fy: buf[k*5+1], corr: int8(min(127, buf[k*5+2]))})
			}
		}
		prev = cur
	}
	jit := 0
	for _, p := range prev {
		net := math.Hypot(float64(p.x-p.fx), float64(p.y-p.fy))
		if net > 3 && float64(p.path)/net > 1.6 {
			jit++
		}
	}
	fmt.Printf("jitter %s[%s]: agents0=%d tracked=%d pairs=%d meanD=%.3f big(0.3-0.5)=%d riderPairs=%d riderBig=%d maxD=%.3f accelSpike(>0.05)=%d tortuous>1.6=%d/%d clampHits=%d lostTrack=%d\n",
		scenario, mode, n, len(prev), total, dSum/math.Max(1, float64(total)), big, riders, riderBig, maxD, spike, jit, n, clampHits, lostTrack)
	st := sim.Stats()
	js, _ := json.Marshal(st)
	fmt.Println("stats:", string(js))
}

/* ==================== SSE 展示服务 ==================== */

// 每个队列快照保留对应版本的只读底图，发送端仅在首帧与版本变化时附加。
type streamFrame struct {
	body   []byte
	mapVer int
	bitmap string
}

type Hub struct {
	mu      sync.Mutex
	clients map[chan streamFrame]struct{}
	joined  bool
}

func newHub() *Hub { return &Hub{clients: map[chan streamFrame]struct{}{}} }
func (h *Hub) add() chan streamFrame {
	c := make(chan streamFrame, 1)
	h.mu.Lock()
	h.clients[c] = struct{}{}
	h.joined = true
	h.mu.Unlock()
	return c
}
func (h *Hub) del(c chan streamFrame) {
	h.mu.Lock()
	delete(h.clients, c)
	h.mu.Unlock()
}

// 零阻塞广播：慢客户端直接丢帧（实时流语义）
func (h *Hub) needsFrame(changed bool) bool {
	h.mu.Lock()
	defer h.mu.Unlock()
	needed := len(h.clients) > 0 && (changed || h.joined)
	h.joined = false
	return needed
}

func (h *Hub) broadcast(b streamFrame) {
	h.mu.Lock()
	for c := range h.clients {
		select {
		case <-c: // 丢弃排队的旧帧，地图版本随新帧一起保留
		default:
		}
		c <- b // 单一生产者，缓冲容量为 1
	}
	h.mu.Unlock()
}

type server struct {
	sim        *Sim
	mu         sync.Mutex
	hub        *Hub
	mapVer     int
	scenario   string
	mode       string
	cleared    bool
	dirty      bool
	speed      float64
	speedAccum float64
	paused     bool
	uncapped   bool
}

func f32sToB64(v []float32) string {
	b := make([]byte, len(v)*4)
	for i, x := range v {
		binary.LittleEndian.PutUint32(b[i*4:], math.Float32bits(x))
	}
	return base64.StdEncoding.EncodeToString(b)
}
func i32sToB64(v []int32) string {
	b := make([]byte, len(v)*4)
	for i, x := range v {
		binary.LittleEndian.PutUint32(b[i*4:], uint32(x))
	}
	return base64.StdEncoding.EncodeToString(b)
}

func (sv *server) nextSteps() int {
	if sv.paused {
		return 0
	}
	if sv.uncapped {
		return 8
	}
	sv.speedAccum += sv.speed
	steps := int(sv.speedAccum)
	sv.speedAccum -= float64(steps)
	return steps
}

func (sv *server) loop() {
	tickDur := time.Second / 60
	t := time.NewTicker(tickDur)
	frame := 0
	lastStatTime := time.Now()
	tickCounter := 0
	simFps := 0.0
	cachedVer := -1
	var bitmap string

	for range t.C {
		sv.mu.Lock()
		stepMs := 0.0
		steps := sv.nextSteps()
		if steps > 0 {
			t0 := time.Now()
			for i := 0; i < steps; i++ {
				sv.sim.Step(16.7)
			}
			stepMs = float64(time.Since(t0).Nanoseconds()) / (1e6 * float64(steps))
			tickCounter += steps
		}

		now := time.Now()
		if sub := now.Sub(lastStatTime); sub >= 250*time.Millisecond {
			simFps = float64(tickCounter) / sub.Seconds()
			tickCounter = 0
			lastStatTime = now
		}

		if !sv.hub.needsFrame(steps > 0 || sv.dirty) {
			sv.mu.Unlock()
			frame++
			continue
		}

		pos, st := sv.sim.Positions()
		stats := sv.sim.Stats()
		if stats == nil {
			sv.dirty = true
			sv.mu.Unlock()
			continue
		}
		refreshOverlays := sv.dirty || steps == 0 || frame%30 == 0
		sv.dirty = false
		stats["scenario"] = sv.scenario
		ver, mode, paused, cleared := sv.mapVer, sv.mode, sv.paused, sv.cleared
		if mode == "flow" {
			stats["corrN"] = 0
		}
		mapChanged := ver != cachedVer
		if mapChanged {
			bitmap = base64.StdEncoding.EncodeToString(sv.sim.MapBitmap())
			cachedVer = ver
		}
		var heatB64, corrB64 string
		if mapChanged || refreshOverlays {
			if sv.sim.Width() <= 1000 {
				heatB64 = base64.StdEncoding.EncodeToString(sv.sim.Heat())
				if mode != "flow" {
					corrB64 = i32sToB64(sv.sim.Corridors())
				}
			}
		}
		speed := sv.speed
		w, h := sv.sim.Width(), sv.sim.Height()
		isUncapped := sv.uncapped
		sv.mu.Unlock()

		hz := simFps
		if paused {
			hz = 0
		}
		msg := map[string]any{
			"engine": "native", "mode": mode, "mapVer": ver, "paused": paused, "cleared": cleared,
			"t": stats["tick"], "pos": f32sToB64(pos), "st": base64.StdEncoding.EncodeToString(st),
			"stats": stats, "speed": speed, "gw": w, "gh": h,
			"stepMs":   math.Round(stepMs*1000) / 1000,
			"simFps":   math.Round(hz*10) / 10,
			"uncapped": isUncapped,
		}
		if heatB64 != "" {
			msg["heat"] = heatB64
			msg["corr"] = corrB64
		}
		if body, err := json.Marshal(msg); err == nil {
			sv.hub.broadcast(streamFrame{body, ver, bitmap})
		} else {
			log.Printf("SSE: %v", err)
		}
		frame++
	}
}

func (sv *server) routes(mux *http.ServeMux) {
	mux.HandleFunc("/", func(w http.ResponseWriter, r *http.Request) {
		w.Header().Set("Content-Type", "text/html; charset=utf-8")
		w.Header().Set("Cache-Control", "no-store")
		content, err := os.ReadFile("ui.html")
		if err != nil {
			content = uiHTML
		}
		_, _ = w.Write(content)
	})
	mux.HandleFunc("/stream", func(w http.ResponseWriter, r *http.Request) {
		w.Header().Set("Content-Type", "text/event-stream")
		w.Header().Set("Cache-Control", "no-cache")
		w.Header().Set("Connection", "keep-alive")
		_, ok := w.(http.Flusher)
		if !ok {
			http.Error(w, "no flush", 500)
			return
		}
		c := sv.hub.add()
		defer sv.hub.del(c)
		lastVer := -1
		writer := http.NewResponseController(w)
		for {
			select {
			case frame := <-c:
				_ = writer.SetWriteDeadline(time.Now().Add(5 * time.Second))
				if _, err := w.Write([]byte("data: ")); err != nil {
					return
				}
				if frame.mapVer != lastVer {
					// body 为 json.Marshal 生成的对象，bitmap 仅含标准 base64 字符。
					if _, err := fmt.Fprintf(w, `%s,"map":"%s"}`, frame.body[:len(frame.body)-1], frame.bitmap); err != nil {
						return
					}
					lastVer = frame.mapVer
				} else if _, err := w.Write(frame.body); err != nil {
					return
				}
				if _, err := w.Write([]byte("\n\n")); err != nil {
					return
				}
				if err := writer.Flush(); err != nil {
					return
				}
				_ = writer.SetWriteDeadline(time.Time{})
			case <-r.Context().Done():
				return
			}
		}
	})
	mux.HandleFunc("/api/scenario", func(w http.ResponseWriter, r *http.Request) {
		w.Header().Set("Content-Type", "application/json")
		name := r.URL.Query().Get("name")
		switch name {
		case "rooms2k", "open2k", "maze2k", "extreme2k", "oppose2k", "cross2k", "mega30x", "ultra600x":
		default:
			http.Error(w, `{"ok":false,"error":"invalid scenario"}`, 400)
			return
		}
		sv.mu.Lock()
		sv.sim.Seed(777)
		n := sv.sim.Scenario(name)
		sv.scenario, sv.cleared, sv.speedAccum = name, false, 0
		sv.dirty = true
		sv.mapVer++
		sv.mu.Unlock()
		fmt.Fprintf(w, "{\"ok\":true,\"agents\":%d}", n)
	})
	mux.HandleFunc("/api/mode", func(w http.ResponseWriter, r *http.Request) {
		w.Header().Set("Content-Type", "application/json")
		m := r.URL.Query().Get("m")
		sv.mu.Lock()
		switch m {
		case "flow":
			sv.sim.SetFlag("corr", 0)
		case "classic":
			sv.sim.SetFlag("corr", 1)
			sv.sim.SetFlag("closedq", 0)
		case "closed":
			sv.sim.SetFlag("corr", 1)
			sv.sim.SetFlag("closedq", 1)
		default:
			sv.mu.Unlock()
			http.Error(w, `{"ok":false,"error":"invalid mode"}`, 400)
			return
		}
		sv.mode = m
		sv.dirty = true
		sv.mu.Unlock()
		_, _ = w.Write([]byte("{\"ok\":true}"))
	})
	mux.HandleFunc("/api/inject", func(w http.ResponseWriter, r *http.Request) {
		w.Header().Set("Content-Type", "application/json")
		n := 500
		if raw := r.URL.Query().Get("n"); raw != "" {
			v, err := strconv.Atoi(raw)
			if err != nil || v < 1 || v > 1000000 {
				http.Error(w, `{"ok":false,"error":"invalid count"}`, 400)
				return
			}
			n = v
		}
		sv.mu.Lock()
		total := sv.sim.SpawnMass(n)
		sv.cleared = total == 0
		sv.dirty = true
		sv.mu.Unlock()
		fmt.Fprintf(w, "{\"ok\":true,\"agents\":%d}", total)
	})
	mux.HandleFunc("/api/clear", func(w http.ResponseWriter, r *http.Request) {
		w.Header().Set("Content-Type", "application/json")
		sv.mu.Lock()
		sv.sim.ClearAgents()
		sv.cleared = true
		sv.dirty = true
		sv.mu.Unlock()
		_, _ = w.Write([]byte("{\"ok\":true}"))
	})
	mux.HandleFunc("/api/speed", func(w http.ResponseWriter, r *http.Request) {
		w.Header().Set("Content-Type", "application/json")
		v, err := strconv.ParseFloat(r.URL.Query().Get("x"), 64)
		if err != nil || math.IsNaN(v) || math.IsInf(v, 0) {
			http.Error(w, `{"ok":false,"error":"invalid speed"}`, 400)
			return
		}
		if v < 0.25 {
			v = 0.25
		}
		if v > 32 {
			v = 32
		}
		sv.mu.Lock()
		sv.speed, sv.speedAccum = v, 0
		sv.dirty = true
		sv.mu.Unlock()
		_, _ = w.Write([]byte("{\"ok\":true}"))
	})
	mux.HandleFunc("/api/uncapped", func(w http.ResponseWriter, r *http.Request) {
		w.Header().Set("Content-Type", "application/json")
		sv.mu.Lock()
		sv.uncapped = !sv.uncapped
		sv.dirty = true
		u := sv.uncapped
		sv.mu.Unlock()
		fmt.Fprintf(w, "{\"ok\":true,\"uncapped\":%v}", u)
	})
	mux.HandleFunc("/api/wall", func(w http.ResponseWriter, r *http.Request) {
		w.Header().Set("Content-Type", "application/json")
		q := r.URL.Query()
		x, ex := strconv.Atoi(q.Get("x"))
		y, ey := strconv.Atoi(q.Get("y"))
		b, eb := strconv.Atoi(q.Get("b"))
		rad, er := strconv.Atoi(q.Get("r"))
		if !q.Has("r") {
			rad, er = 1, nil
		}
		if ex != nil || ey != nil || eb != nil || er != nil || rad < 1 || rad > 64 || (b != 0 && b != 1) {
			http.Error(w, `{"ok":false,"error":"invalid brush"}`, 400)
			return
		}
		sv.mu.Lock()
		if x < 0 || y < 0 || x >= sv.sim.Width() || y >= sv.sim.Height() {
			sv.mu.Unlock()
			http.Error(w, `{"ok":false,"error":"invalid brush"}`, 400)
			return
		}
		sv.sim.SetBlockedBrush(x, y, rad, b)
		sv.mapVer++
		sv.dirty = true
		sv.mu.Unlock()
		_, _ = w.Write([]byte("{\"ok\":true}"))
	})
	mux.HandleFunc("/api/pause", func(w http.ResponseWriter, r *http.Request) {
		w.Header().Set("Content-Type", "application/json")
		sv.mu.Lock()
		sv.paused = !sv.paused
		sv.dirty = true
		p := sv.paused
		sv.mu.Unlock()
		fmt.Fprintf(w, "{\"ok\":true,\"paused\":%v}", p)
	})
}

func runStress(nAgents int, scenario string) {
	sim := NewSim()
	defer sim.Close()
	sim.Seed(777)
	sim.SetFlag("corr", 1)
	sim.SetFlag("closedq", 1)
	sim.Scenario(scenario)
	if nAgents > 2000 {
		sim.SpawnMass(nAgents - 2000)
	}
	actual := int(C.cfx_agent_count(sim.p))
	fmt.Printf("=== STRESS TEST: %s with %d agents ===\n", scenario, actual)
	const ticks = 300
	samples := make([]float64, 0, ticks)
	t0 := time.Now()
	for i := 0; i < ticks; i++ {
		ts := time.Now()
		sim.Step(16.7)
		samples = append(samples, float64(time.Since(ts).Nanoseconds())/1e6)
	}
	wall := time.Since(t0).Seconds()
	sort.Float64s(samples)
	p50 := samples[len(samples)/2]
	p95 := samples[int(float64(len(samples))*0.95)]
	maxMs := samples[len(samples)-1]
	fps := float64(ticks) / wall
	st := sim.Stats()
	js, _ := json.Marshal(st)

	// 重叠对数审计
	pos, _ := sim.Positions()
	overlapCount, exactOverlapCount := countOverlaps(pos, sim.Width(), sim.Height())

	fmt.Printf("Results: %d ticks in %.2fs (%.1f FPS) | Avg=%.3fms P50=%.3fms P95=%.3fms Max=%.3fms\n",
		ticks, wall, fps, avg(samples), p50, p95, maxMs)
	fmt.Printf("Overlaps (d < 0.40): %d pairs | Coincident (d < 0.05): %d pairs | Stats: %s\n", overlapCount, exactOverlapCount, string(js))
}

func countOverlaps(pos []float32, w, h int) (int, int) {
	if len(pos) == 0 {
		return 0, 0
	}
	nAg := len(pos) / 2
	gridHMap := make([][]int, w*h)
	for i := 0; i < nAg; i++ {
		gx, gy := int(pos[i*2]), int(pos[i*2+1])
		if gx >= 0 && gx < w && gy >= 0 && gy < h {
			cell := gy*w + gx
			gridHMap[cell] = append(gridHMap[cell], i)
		}
	}
	overlapCount := 0
	exactOverlapCount := 0
	for cell := 0; cell < w*h; cell++ {
		cx, cy := cell%w, cell/w
		for _, i := range gridHMap[cell] {
			x1, y1 := pos[i*2], pos[i*2+1]
			for dy := -1; dy <= 1; dy++ {
				for dx := -1; dx <= 1; dx++ {
					nx, ny := cx+dx, cy+dy
					if nx < 0 || ny < 0 || nx >= w || ny >= h {
						continue
					}
					ncell := ny*w + nx
					for _, j := range gridHMap[ncell] {
						if j > i {
							ddx := x1 - pos[j*2]
							ddy := y1 - pos[j*2+1]
							d2 := ddx*ddx + ddy*ddy
							if d2 < 0.40*0.40 {
								overlapCount++
							}
							if d2 < 0.05*0.05 {
								exactOverlapCount++
							}
						}
					}
				}
			}
		}
	}
	return overlapCount, exactOverlapCount
}

func runStress50k(scenario string) {
	sim := NewSim()
	defer sim.Close()
	sim.Seed(777)
	sim.SetFlag("corr", 1)
	sim.SetFlag("closedq", 1)
	nInit := sim.Scenario(scenario)
	if nInit < 50000 {
		sim.SpawnMass(50000 - nInit)
	}
	actual := int(C.cfx_agent_count(sim.p))
	fmt.Printf("================================================================================\n")
	fmt.Printf("⚡ CFX-Nav 50,000 (5w) 粒子极限推演与瞬间路径规划基准: %s (实测个体: %d)\n", scenario, actual)
	fmt.Printf("================================================================================\n")

	// 1. 测量 0.1s (100ms) 瞬间计算窗口内的全量路径规划与步进能力
	const budgetMs = 100.0
	tBegin := time.Now()
	ticksIn01s := 0
	for {
		sim.Step(16.7)
		ticksIn01s++
		if float64(time.Since(tBegin).Nanoseconds())/1e6 >= budgetMs {
			break
		}
	}
	elapsed01s := float64(time.Since(tBegin).Nanoseconds()) / 1e6
	fps01s := float64(ticksIn01s) / (elapsed01s / 1000.0)

	// 2. 连续采样 200 帧统计精确延迟分布
	const sampleTicks = 200
	samples := make([]float64, 0, sampleTicks)
	for i := 0; i < sampleTicks; i++ {
		ts := time.Now()
		sim.Step(16.7)
		samples = append(samples, float64(time.Since(ts).Nanoseconds())/1e6)
	}
	sort.Float64s(samples)
	p50 := samples[len(samples)/2]
	p95 := samples[int(float64(len(samples))*0.95)]
	maxMs := samples[len(samples)-1]
	meanMs := avg(samples)

	st := sim.Stats()
	js, _ := json.Marshal(st)
	stuckCount := int(f64(st, "stuck"))
	aliveCount := int(f64(st, "alive"))

	// 3. 硬核物理防重叠检验 (检查 5w 粒子中任意两实体间距 d < 0.40 与 d < 0.05 的重叠对数)
	pos, _ := sim.Positions()
	overlapCount, exactOverlapCount := countOverlaps(pos, sim.Width(), sim.Height())

	fmt.Printf("🎯 [0.1s 瞬间能力审计]:\n")
	fmt.Printf("   - 耗时时间窗口: %.2f ms (目标 ≤ 100.0 ms)\n", elapsed01s)
	fmt.Printf("   - 瞬间推演总帧数: %d 帧 (相当于 %d 步连续时空规划与动态避障)\n", ticksIn01s, ticksIn01s)
	fmt.Printf("   - 瞬间计算吞吐量: %.1f 帧/秒 (每秒处理 %.2f 万粒子·帧)\n", fps01s, float64(actual)*fps01s/10000.0)
	fmt.Printf("🎯 [单帧高精度延迟审计]:\n")
	fmt.Printf("   - 单帧平均耗时: %.3f ms\n", meanMs)
	fmt.Printf("   - P50 延迟: %.3f ms | P95 延迟: %.3f ms | 最大延迟: %.3f ms\n", p50, p95, maxMs)
	fmt.Printf("🎯 [硬核防重叠与自动绕路指标]:\n")
	fmt.Printf("   - 实体重叠对数 (d < 0.40): %d 对\n", overlapCount)
	fmt.Printf("   - 近重合对数 (d < 0.05): %d 对\n", exactOverlapCount)
	fmt.Printf("🎯 [群体存活与停滞散点审计]:\n")
	fmt.Printf("   - 存活个体数: %d | 深度停滞散点数 (stuckT > 240): %d 个\n", aliveCount, stuckCount)
	fmt.Printf("🎯 [状态与动力学指标]:\n   %s\n", string(js))
	fmt.Printf("================================================================================\n")
}

type OverlapResult struct {
	TotalPairs int
	MinDist    float64
}

func computeOverlapsDetailed(pos []float32, w, h int, xmin, xmax, ymin, ymax float32) OverlapResult {
	res := OverlapResult{TotalPairs: 0, MinDist: 1e9}
	if len(pos) < 4 {
		return res
	}
	nAg := len(pos) / 2
	grid := make([][]int, w*h)
	filteredCount := 0
	for i := 0; i < nAg; i++ {
		x, y := pos[i*2], pos[i*2+1]
		if xmin >= 0 && (x < xmin || x > xmax || y < ymin || y > ymax) {
			continue
		}
		gx, gy := int(x), int(y)
		if gx < 0 {
			gx = 0
		} else if gx >= w {
			gx = w - 1
		}
		if gy < 0 {
			gy = 0
		} else if gy >= h {
			gy = h - 1
		}
		cell := gy*w + gx
		grid[cell] = append(grid[cell], i)
		filteredCount++
	}
	if filteredCount < 2 {
		return res
	}

	nb := [4][2]int{{1, 0}, {0, 1}, {1, 1}, {-1, 1}}
	for y := 0; y < h; y++ {
		for x := 0; x < w; x++ {
			cell := y*w + x
			list := grid[cell]
			for idx, i := range list {
				x1, y1 := pos[i*2], pos[i*2+1]
				for _, j := range list[idx+1:] {
					dx := x1 - pos[j*2]
					dy := y1 - pos[j*2+1]
					d := math.Hypot(float64(dx), float64(dy))
					if d < res.MinDist {
						res.MinDist = d
					}
					if d < 0.40 {
						res.TotalPairs++
					}
				}
				for k := 0; k < 4; k++ {
					nx, ny := x+nb[k][0], y+nb[k][1]
					if nx < 0 || nx >= w || ny < 0 || ny >= h {
						continue
					}
					ncell := ny*w + nx
					for _, j := range grid[ncell] {
						dx := x1 - pos[j*2]
						dy := y1 - pos[j*2+1]
						d := math.Hypot(float64(dx), float64(dy))
						if d < res.MinDist {
							res.MinDist = d
						}
						if d < 0.40 {
							res.TotalPairs++
						}
					}
				}
			}
		}
	}
	return res
}

func runScenarioAudit(scenario string) {
	sim := NewSim()
	defer sim.Close()
	sim.Seed(777)
	sim.SetFlag("corr", 1)
	sim.SetFlag("closedq", 1)

	n := sim.Scenario(scenario)
	fmt.Printf("================================================================================\n")
	fmt.Printf("🎯 CFX-Nav 多目标动力学与对冲/交叉穿插基准测试: %s (初始个体: %d)\n", scenario, n)
	fmt.Printf("================================================================================\n")

	const ticks = 600
	samples := make([]float64, 0, ticks)
	var maxMidOvlp, maxAllOvlp int
	globalMinDist := 1e9

	switch scenario {
	case "oppose2k":
		fmt.Printf("主干道范围: X in [12, 84], Y in [16, 37] | 对冲中心区: X in [32, 64]\n\n")
		fmt.Printf("%6s %8s %8s %8s %8s %10s %10s %8s %9s %9s %10s\n",
			"Tick", "Alive", "Arrive", "MidAg0", "MidAg1", "MeanY0", "MeanY1", "DeltaY", "MidOvlp", "AllOvlp", "MinDist")
		fmt.Println(strings.Repeat("-", 98))
	case "cross2k":
		fmt.Printf("十字路口交汇区: X in [36, 60], Y in [19, 35]\n\n")
		fmt.Printf("%6s %8s %8s %8s %8s %9s %9s %10s %10s %10s\n",
			"Tick", "Alive", "Arrive", "Cross0", "Cross1", "XingOvlp", "AllOvlp", "MinDist", "PassedX", "PassedY")
		fmt.Println(strings.Repeat("-", 98))
	default:
		fmt.Printf("%6s %8s %8s %9s %10s\n", "Tick", "Alive", "Arrive", "AllOvlp", "MinDist")
		fmt.Println(strings.Repeat("-", 60))
	}

	for t := 1; t <= ticks; t++ {
		ts := time.Now()
		sim.Step(16.7)
		stepMs := float64(time.Since(ts).Nanoseconds()) / 1e6
		samples = append(samples, stepMs)

		if t%50 == 0 || t == 1 || t == ticks {
			pos, st := sim.Positions()
			stats := sim.Stats()
			alive := int(f64(stats, "alive"))
			arrived := int(f64(stats, "arrived"))
			nAg := len(st)

			allOvlp := computeOverlapsDetailed(pos, sim.Width(), sim.Height(), -1, -1, -1, -1)
			if allOvlp.TotalPairs > maxAllOvlp {
				maxAllOvlp = allOvlp.TotalPairs
			}
			if allOvlp.MinDist < globalMinDist {
				globalMinDist = allOvlp.MinDist
			}

			if scenario == "oppose2k" {
				mid0, mid1 := 0, 0
				sumY0, sumY1 := 0.0, 0.0
				for i := 0; i < nAg; i++ {
					x, y := pos[i*2], pos[i*2+1]
					field := int(st[i] >> 4)
					if x >= 32.0 && x <= 64.0 {
						if field == 0 {
							mid0++
							sumY0 += float64(y)
						} else {
							mid1++
							sumY1 += float64(y)
						}
					}
				}
				meanY0 := 0.0
				if mid0 > 0 {
					meanY0 = sumY0 / float64(mid0)
				}
				meanY1 := 0.0
				if mid1 > 0 {
					meanY1 = sumY1 / float64(mid1)
				}
				deltaY := 0.0
				if mid0 > 0 && mid1 > 0 {
					deltaY = meanY0 - meanY1
				}

				midOvlp := computeOverlapsDetailed(pos, sim.Width(), sim.Height(), 32.0, 64.0, 16.0, 38.0)
				if midOvlp.TotalPairs > maxMidOvlp {
					maxMidOvlp = midOvlp.TotalPairs
				}

				fmt.Printf("%6d %8d %8d %8d %8d %10.2f %10.2f %8.2f %9d %9d %10.3f\n",
					t, alive, arrived, mid0, mid1, meanY0, meanY1, deltaY, midOvlp.TotalPairs, allOvlp.TotalPairs, allOvlp.MinDist)
			} else if scenario == "cross2k" {
				xing0, xing1 := 0, 0
				alive0, alive1 := 0, 0
				alivePassedX, alivePassedY := 0, 0
				for i := 0; i < nAg; i++ {
					x, y := pos[i*2], pos[i*2+1]
					field := int(st[i] >> 4)
					if field == 0 {
						alive0++
						if x > 60.0 {
							alivePassedX++
						}
					} else {
						alive1++
						if y > 35.0 {
							alivePassedY++
						}
					}
					if x >= 36.0 && x <= 60.0 && y >= 19.0 && y <= 35.0 {
						if field == 0 {
							xing0++
						} else {
							xing1++
						}
					}
				}
				passedX := (1000 - alive0) + alivePassedX
				passedY := (1000 - alive1) + alivePassedY
				xingOvlp := computeOverlapsDetailed(pos, sim.Width(), sim.Height(), 36.0, 60.0, 19.0, 35.0)
				if xingOvlp.TotalPairs > maxMidOvlp {
					maxMidOvlp = xingOvlp.TotalPairs
				}

				fmt.Printf("%6d %8d %8d %8d %8d %9d %9d %10.3f %10d %10d\n",
					t, alive, arrived, xing0, xing1, xingOvlp.TotalPairs, allOvlp.TotalPairs, allOvlp.MinDist, passedX, passedY)
			} else {
				fmt.Printf("%6d %8d %8d %9d %10.3f\n", t, alive, arrived, allOvlp.TotalPairs, allOvlp.MinDist)
			}
		}
	}

	sort.Float64s(samples)
	p50 := samples[len(samples)/2]
	p95 := samples[int(float64(len(samples))*0.95)]
	maxMs := samples[len(samples)-1]
	meanMs := avg(samples)
	fps := 1000.0 / meanMs

	st := sim.Stats()
	alive := int(f64(st, "alive"))
	arrived := int(f64(st, "arrived"))
	stuck := int(f64(st, "stuck"))

	fmt.Println()
	fmt.Printf("================================================================================\n")
	fmt.Printf("📊 [%s 动力学穿插与稳定性审计总结]:\n", scenario)
	fmt.Printf("   - 600 帧总推演平均延迟: %.3f ms (吞吐: %.1f FPS)\n", meanMs, fps)
	fmt.Printf("   - 延迟分布: P50=%.3f ms | P95=%.3f ms | 最大延迟=%.3f ms\n", p50, p95, maxMs)
	if scenario == "oppose2k" {
		fmt.Printf("   - 中心对冲区采样峰值重叠对数 (d < 0.40): %d 对\n", maxMidOvlp)
	} else if scenario == "cross2k" {
		fmt.Printf("   - 十字交汇区峰值重叠对数 (d < 0.40): %d 对\n", maxMidOvlp)
	}
	fmt.Printf("   - 全图采样峰值重叠对数 (d < 0.40): %d 对\n", maxAllOvlp)
	if globalMinDist < 1e9 {
		fmt.Printf("   - 采样邻域内最小间距: %.3f (目标 HARD_D=0.44)\n", globalMinDist)
	}
	fmt.Printf("   - 到达终点离场数: %d | 最终存活数: %d\n", arrived, alive)
	fmt.Printf("   - 深度停滞个体 (stuckT > 240): %d 个\n", stuck)
	fmt.Printf("================================================================================\n")
}

func runStuckAudit(sc string) {
	sim := NewSim()
	defer sim.Close()
	sim.Seed(777)
	sim.SetFlag("corr", 1)
	sim.SetFlag("closedq", 1)
	sim.Scenario(sc)
	fmt.Printf("=== 散点原地不动深度检索 ON %s ===\n", sc)

	// 跑 600 帧再审计：stuckT 逐帧累积，1 帧后审计无意义（stuckT<=2）
	const ticks = 600
	for i := 0; i < ticks; i++ {
		sim.Step(16.7)
	}
	na := int(C.cfx_agent_count(sim.p))
	if na < 1 {
		fmt.Println("当前存活个体: 0（无受困可审计）")
		return
	}
	buf := make([]float32, na*5)
	actual := int(C.cfx_debug_agents(sim.p, (*C.float)(unsafe.Pointer(&buf[0])), C.int(na)))
	if actual < 1 {
		fmt.Println("当前存活个体: 0（全程已清空，无受困可审计）")
		return
	}
	fmt.Printf("当前存活个体: %d\n", actual)

	// 受困分布：深困=stuckT>240（与 cfx_copy_positions 位1 同口径），浅困=60~240
	gridW, gridH := sim.Width(), sim.Height()
	deep, shallow := 0, 0
	buckets := map[[2]int]int{} // 8×8 粗粒度区域桶，定位受困热点聚集区
	for i := 0; i < actual; i++ {
		st := int(buf[i*5+4])
		if st <= 60 {
			continue
		}
		if st > 240 {
			deep++
		} else {
			shallow++
		}
		bx := int(buf[i*5]) * 8 / gridW
		by := int(buf[i*5+1]) * 8 / gridH
		buckets[[2]int{bx, by}]++
	}
	fmt.Printf("受困个体: 深困(>240)=%d (%.2f%%)  浅困(60~240)=%d (%.2f%%)\n",
		deep, 100*float64(deep)/float64(actual), shallow, 100*float64(shallow)/float64(actual))
	if len(buckets) == 0 {
		fmt.Println("无受困个体（0 锁死）")
		return
	}
	type kv struct {
		k [2]int
		v int
	}
	var ss []kv
	for k, v := range buckets {
		ss = append(ss, kv{k, v})
	}
	sort.Slice(ss, func(i, j int) bool { return ss[i].v > ss[j].v })
	fmt.Println("--- 受困热点区域分布 (格范围: 个数) ---")
	for _, e := range ss {
		fmt.Printf("  x[%d,%d) y[%d,%d): %d 个\n",
			e.k[0]*gridW/8, (e.k[0]+1)*gridW/8, e.k[1]*gridH/8, (e.k[1]+1)*gridH/8, e.v)
	}
}

func runBuildStress() {
	sim := NewSim()
	defer sim.Close()
	sim.Seed(777)
	sim.SetFlag("corr", 1)
	sim.SetFlag("closedq", 1)
	sim.Scenario("mega30x")

	fmt.Printf("=== 建造前后性能对比测试 (mega30x, 50,000 agents) ===\n")
	// 1. 建造前跑 100 帧
	samplesBefore := make([]float64, 0, 100)
	for i := 0; i < 100; i++ {
		ts := time.Now()
		sim.Step(16.7)
		samplesBefore = append(samplesBefore, float64(time.Since(ts).Nanoseconds())/1e6)
	}
	meanBefore := avg(samplesBefore)
	fpsBefore := 1000.0 / meanBefore
	fmt.Printf("【建造前】100帧平均耗时: %.3f ms (FPS: %.1f)\n", meanBefore, fpsBefore)

	// 2. 模拟连续画墙建造 (在地图关键位置刷墙拦截大部队，封堵走廊通道)
	tBuild := time.Now()
	// 在终点前筑起一道隔离墙 (x=500, y 从 100 到 220)
	for y := 100; y <= 220; y += 4 {
		sim.SetBlockedBrush(500, y, 4, 1)
	}
	buildMs := float64(time.Since(tBuild).Nanoseconds()) / 1e6
	fmt.Printf("【建造操作】连续画墙筑坝耗时: %.3f ms\n", buildMs)

	// 3. 建造后跑 200 帧
	samplesAfter := make([]float64, 0, 200)
	for i := 0; i < 200; i++ {
		ts := time.Now()
		sim.Step(16.7)
		samplesAfter = append(samplesAfter, float64(time.Since(ts).Nanoseconds())/1e6)
	}
	meanAfter := avg(samplesAfter)
	fpsAfter := 1000.0 / meanAfter
	sort.Float64s(samplesAfter)
	p95After := samplesAfter[int(float64(len(samplesAfter))*0.95)]
	maxAfter := samplesAfter[len(samplesAfter)-1]
	fmt.Printf("【建造后】200帧平均耗时: %.3f ms (FPS: %.1f), P95: %.3f ms, Max: %.3f ms\n", meanAfter, fpsAfter, p95After, maxAfter)
	fmt.Printf("性能衰减倍数: %.2f 倍\n", meanAfter/meanBefore)
}

func main() {
	bench := flag.Bool("bench", false, "run A/B benchmark matrix and exit")
	mega := flag.Bool("mega", false, "run 36x mega map (576x324, 186k cells) multi-obstacle stress test with 50,000 agents")
	buildStress := flag.Bool("buildstress", false, "test fps before and after dynamic building")
	stuckAudit := flag.Bool("stuckaudit", false, "audit stuck agents details")
	stress := flag.Int("stress", 0, "run high-concurrency stress test with N agents, e.g. -stress 10000")
	stress50k := flag.Bool("stress50k", false, "run 50,000 agents instant path calculation & simulation benchmark (<= 0.1s)")
	diag := flag.String("diag", "", "diagnose closed-queue mode on scenario, e.g. maze2k")
	jitter := flag.String("jitter", "", "per-tick displacement jitter audit, e.g. rooms2k or rooms2k:flow")
	serve := flag.String("serve", "", "serve UI at addr, e.g. :8937")
	scenario := flag.String("scenario", "rooms2k", "scenario for benchmark or initial scenario for server mode")
	flag.Parse()

	scenarioPassed := false
	flag.Visit(func(f *flag.Flag) {
		if f.Name == "scenario" {
			scenarioPassed = true
		}
	})

	if *mega {
		runStress50k("mega30x")
		return
	}

	if *stuckAudit {
		runStuckAudit(*scenario)
		return
	}

	if *buildStress {
		runBuildStress()
		return
	}

	if *stress50k {
		runStress50k(*scenario)
		return
	}

	if *stress > 0 {
		runStress(*stress, *scenario)
		return
	}
	if *jitter != "" {
		runJitter(*jitter)
		return
	}
	if *diag != "" {
		runDiag(*diag)
		return
	}
	if *bench {
		runBench()
		return
	}
	if *serve != "" {
		sim := NewSim()
		sim.Seed(777)
		sim.SetFlag("corr", 1)
		sim.SetFlag("closedq", 1)
		n := sim.Scenario(*scenario)
		sv := &server{sim: sim, hub: newHub(), mapVer: 1, speed: 1, mode: "closed", scenario: *scenario}
		go sv.loop()
		mux := http.NewServeMux()
		sv.routes(mux)
		address := *serve
		if strings.HasPrefix(address, ":") {
			address = "127.0.0.1" + address
		}
		log.Printf("CFX-Nav native UI @ http://%s  (scenario=%s agents=%d)", address, *scenario, n)
		log.Fatal(http.ListenAndServe(*serve, mux))
		return
	}
	if scenarioPassed {
		runScenarioAudit(*scenario)
		return
	}
	flag.Usage()
}
