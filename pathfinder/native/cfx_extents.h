#ifndef CFX_EXTENTS_H
#define CFX_EXTENTS_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 实体长宽几何外形参数（外挂侧挂式设计，支持游戏内大型单位通行判定与动态包围盒） */
typedef struct {
  float width;          /* 实体横向宽度 (如 1.0, 2.0) */
  float height;         /* 实体纵向长度 (如 1.0, 3.0) */
  float radius;         /* 外接包围圆半径 = 0.5 * sqrt(w*w + h*h) */
  uint8_t minClearance; /* 通过所需拓扑最小通道净空 = ceil(min(w, h)) */
} cfx_extent_t;

/* 开启或关闭实体长宽扩展特性（可插拔式，默认关闭以保障 50,000 粒子极致性能） */
void cfx_extents_enable(void* sim, int enable);
int  cfx_extents_is_enabled(void* sim);

/* 为特定实体设置长宽尺寸参数 (agentId 对应游戏中的大体型单位，如 2x2 投石车或坦克) */
int  cfx_extents_set_agent_size(void* sim, int agentId, float width, float height);

/* 获取特定实体的长宽尺寸参数 */
int  cfx_extents_get_agent_size(void* sim, int agentId, float* outW, float* outH, float* outRadius);

/* O(1) 极速通道通过性判定：基于双趟 Clearance 距离场判定该尺寸实体是否能通过目标网格 (x, y) */
int  cfx_extents_can_pass(void* sim, int agentId, int x, int y);

/* O(1) 极速通道通过性判定（网格索引版本） */
int  cfx_extents_can_pass_cell(void* sim, int agentId, int cellIdx);

/* 计算指定长宽所需的最小拓扑净空等级 [1..4] */
uint8_t cfx_extents_calc_min_clearance(float width, float height);

/* 销毁当前模拟器绑定的扩展表 */
void cfx_extents_cleanup(void* sim);

/* ---- 核心只读访问器（cfx_core.cpp 实现）：extents 侧获取地图信息一律走此通道，
   严禁直接窥探 cfx::Sim 内存布局（严格别名 UB + 字段重排即静默读错） ---- */
void cfx_sim_wh(void* sim, int* outW, int* outH);
int  cfx_sim_blocked_at(void* sim, int cellIdx);   /* 越界/阻挡返回 1 */
int  cfx_sim_clearance_at(void* sim, int cellIdx); /* 越界/无数据返回 1 */

/* 每个 sim 独立持有外形参数。不同实例可以并发使用。传入的 sim 必须仍然有效，
   同一实例的配置、仿真更新和销毁须与其他读写互斥。 */

#ifdef __cplusplus
}
#endif

#endif /* CFX_EXTENTS_H */
