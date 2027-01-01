# CFX Nav 游戏接入

本 SDK 采用 [MIT 许可证](LICENSE)。将 SDK 拷贝到游戏项目时，请保留 `LICENSE`。CMake 安装时会将许可文本写入安装前缀下的 `share/licenses/cfx_nav/LICENSE`（默认路径）。

这是可独立编译的 CPU 网格算法库。一个句柄管理一张矩形地图，可以按需增加共享目标和密度模型。游戏决定什么时候更新地图、移动角色、执行碰撞和绘制。核心使用 C++17 标准库，公开接口见 [cfx_nav.h](include/cfx_nav.h)。不依赖 Go、OpenMP、图形设备、网页服务或特定游戏引擎。

| 项目需求 | 推荐用法 | 每次更新的工作 |
| --- | --- | --- |
| RPG、塔防、RTS 的独立角色 | 创建时传 `volume_side=0` | 角色保留自己的 ID 和坐标。批量查询下一格或单位方向 |
| 全部角色各自选目标 | 创建时传 `CFX_NAV_QUERY_ONLY` | 只存地形，通过 `find_path` 或分帧查询计算指定路线 |
| 玩家点击移动、单个 NPC 临时改道 | 建图后用 `cfx_nav_find_path` | 用 A* 搜索独立目标，保留共享流场及其他单位的目的地 |
| 多出口、不同地面代价 | 多目标数组，可加 `CFX_NAV_TERRAIN` | 一次反向求解供所有角色查询 |
| 开关门、施工、道路变化 | 普通变化用 `patch`，较大的变化可分批重建 | 局部修复可能传播到整张图。分批模式在完成前持续提供旧图 |
| 区域疏散、密度可视化 | 创建时选 `volume_side=1..64` | 推进各连通区域的质量，按需读取密度和临时采样点 |
| 带楼层、不同体型或阵营 | 按楼层、可通行规则或目的地组建独立实例 | 引擎负责跨层连接、不同半径的障碍膨胀及实例选择 |

## 示例与构建

| 语言 | 可运行入口 | 说明 |
| --- | --- | --- |
| C99 | [game.c](examples/game.c) | 两个出口、动态切换门、原地批量更新 |
| C++17 | [steering.cpp](examples/steering.cpp) | 世界 XZ 坐标、格心、归一化方向、自动释放 |
| C++17 宿主任务 | [batch_jobs.hpp](examples/batch_jobs.hpp) 和 [bench_jobs.cpp](tests/bench_jobs.cpp) | 复用工作线程，支持方向码、单位向量和下一格 |
| C# | [CfxNav.cs](bindings/CfxNav.cs) 和 [Game.cs](examples/Game.cs) | P/Invoke、SafeHandle、分批更新和密度采样 |
| Rust | [nav.rs](bindings/nav.rs) 和 [game.rs](examples/game.rs) | 纯寻路封装、借用只读地图、自动释放和跨线程查询 |
| JavaScript | [nav.mjs](bindings/nav.mjs) 和 [game.mjs](examples/game.mjs) | 同一 C ABI 编译到 WebAssembly，可在浏览器或 Node 使用 |
| Python 3 | [game.py](examples/game.py) | 标准库 ctypes，直接读取成本表 |

Windows x64 发布包中的 `sdk/build/shared/cfx_nav.dll` 可直接供 C#、Python 和 MinGW 客户端使用。MinGW 静态库在 `sdk/build/static`。MSVC 工程使用 `sdk/build/msvc-release/install` 下的 DLL 和导入库，或 `sdk/build/msvc-static/install` 下的静态库，二者都含可迁移的 CMake 配置。请按工具链选择一套，避免将不同构建的同名 DLL 放在同一个程序目录。

MSVC 用户可在 x64 开发者终端运行 `.\sdk\build-msvc.ps1 -Verify -Benchmark`，安装产物在上述两个 `install` 目录。添加 `-Rust` 会同时编译并运行 Rust 示例。加上 `-LlvmObjcopy llvm-objcopy.exe` 可以从已安装的静态库中清理本机 CodeView 构建路径。该构建脚本需要 CMake 和 Ninja。使用 MSVC 版 DLL 的运行环境还需有对应的 Visual C++ 运行时。

Windows 上有 MinGW-w64、CMake 和 Ninja 时，在仓库根目录运行下列命令。若只取出 SDK 目录，在该目录中执行 `.\build-windows.ps1 -Verify -Benchmark` 即可。

```powershell
.\sdk\build-windows.ps1 -Verify -Benchmark
.\sdk\build\shared\cfx_game.exe
.\sdk\build\shared\cfx_steering.exe
python -B sdk/examples/game.py sdk/build/shared/cfx_nav.dll
```

其他 CMake 工程可直接 `add_subdirectory`。静态链接时，最终链接步骤要能解析 C++ 标准库。将 C++ 编译器和运行库配置与宿主工程保持一致。C++ 异常在库内部处理，不跨越 C ABI。

```cmake
add_subdirectory(vendor/cfx_nav)
target_link_libraries(my_game PRIVATE cfx::nav)
```

也可以独立构建。将 `-DBUILD_SHARED_LIBS=ON` 改成 `OFF` 得到静态库。安装后还可以使用 `find_package(cfx_nav CONFIG REQUIRED)` 和 `cfx::nav`。

```sh
cmake -S sdk -B out/nav -DCMAKE_BUILD_TYPE=Release -DBUILD_SHARED_LIBS=ON -DCFX_NAV_TESTS=ON -DCFX_NAV_BENCHMARK=ON
cmake --build out/nav --config Release
cmake -E chdir out/nav ctest -C Release --output-on-failure
cmake --install out/nav --config Release --prefix out/install
```

可以用 [独立消费工程](tests/consumer/CMakeLists.txt) 验证 `find_package`。在 MSVC x64 开发者终端中将下列路径换成自己的安装目录即可。

```powershell
cmake -S sdk/tests/consumer -B out/game -G Ninja -DCMAKE_BUILD_TYPE=Release "-DCMAKE_PREFIX_PATH=$PWD/sdk/build/msvc-release/install"
cmake --build out/game
cmake -E chdir out/game ctest --output-on-failure
```

**Windows 使用方式**。MinGW 动态库是 `build/shared/cfx_nav.dll`，MinGW 导入库为 `libcfx_nav.dll.a`。使用 MSVC 时请配套使用 MSVC 构建生成的 `cfx_nav.lib` 和 `cfx_nav.dll`。两种编译器的 C++ 静态库不可混用。手动链接 DLL 时在调用方定义 `CFX_NAV_USE_DLL`。通过 CMake 目标链接会自动处理。静态库不要定义这个宏。

**Unity 或 Godot C#**。将匹配目标平台的本地库作为原生插件，与 [C# 包装器](bindings/CfxNav.cs) 一起交付。Windows x64 的 Unity 项目可把 DLL 放在 `Assets/Plugins/x86_64`，C# 文件放到自己的脚本目录。在初始化时创建 `NavGrid`，在固定更新里对复用的数组调用 `Directions`，在场景卸载时调用 `Dispose`。Godot 的 C# 项目可以使用相同类，在物理更新时调用。C# 示例可直接用 .NET 编译，不需要游戏编辑器。使用其他目标平台时需重新编译和检查插件打包。

**Unreal、Godot C++、自研引擎**。可用 C 接口接入独立模块，或按宿主工具链从源码构建静态库。将当前角色的世界坐标转换为格索引，使用批量方向或下一格格心作为移动意图。把碰撞检测、局部避让、速度限制和动画留在引擎中。对于必须避开对角切墙的连续移动，跟随下一格格心并检查真实碰撞体半径。算法提供矩形网格导航，三维导航网格、坡面和跳跃边需要宿主做转换。

**Rust**。纯寻路模块使用标准库和 C ABI。地图的借用视图只在当前不可变借用期间有效。多个线程可读取同一地图，每个线程独立持有 `Query`。静态和动态库的依赖由宿主工程选择。以下示例在 Windows x64 MSVC 开发者终端中使用动态库。

```powershell
rustc --edition=2021 -O sdk/examples/game.rs -L native=sdk/build/msvc-release/install/lib -o sdk/build/msvc-release/install/bin/game_rust.exe
.\sdk\build\msvc-release\install\bin\game_rust.exe
```

**浏览器和 Node**。已有预编译包时直接运行 `node sdk/examples/game.mjs`。从源码重建需要 Python 3 和已配置的 Emscripten。可用 `--compiler` 指定 `em++.bat` 或 `em++.py`。浏览器项目需要同时部署生成的 `cfx_nav.mjs`、`cfx_nav.wasm` 和 [JS 包装器](bindings/nav.mjs)，保证 WebAssembly 文件以 `application/wasm` 返回。计算在本地 CPU 执行。大地图首次建图可以放到游戏自己的 Worker 中。

```sh
python -B sdk/build_wasm.py
node sdk/examples/game.mjs
node sdk/tests/bench_wasm.mjs
# 下面的浏览器测试另需 Python Playwright 和 Chromium
python -B sdk/tests/test_wasm.py --benchmark
```

```js
import createNav from "./build/wasm/cfx_nav.mjs";
import { NavGrid } from "./bindings/nav.mjs";
const wasm = await createNav();
const nav = new NavGrid(wasm, 100, 100);
nav.build(new Uint8Array(10000), new Uint32Array([9999]));
const cells = new Uint32Array([0, 38, 107]);
const xy = new Float32Array(cells.length * 2);
nav.directions(cells, xy);  // [dx0,dy0,dx1,dy1,...]
// 场景销毁时释放原生对象和 Wasm 暂存区
nav.dispose();
```

## 地图和寻路规则

- 格 ID 为 `y * width + x`。范围从 0 到 `width*height-1`。世界坐标先减去原点、除以格边长并向下取整，越界须先处理。二维 X/Y 或三维 X/Z 皆可，地图的正方向由游戏约定。
- 宽高各为 1 到 65,535，乘积至多 16,777,216。内存峰值受地图、分区、编辑和工具链影响，大图请在加载阶段分配。构建会复制输入，`stride` 的单位是字节，传 0 等于宽度。
- 默认每格一个字节，0 表示可通行，非零表示阻挡。设置 `CFX_NAV_TERRAIN` 后，0 表示阻挡，1 到 15 表示进入该格的成本倍率。两套编码不能混用。
- 默认允许八向走法，斜移必须两侧正交格都可通行。`CFX_NAV_FOUR_WAY` 限制为四向。直移成本为 10，斜移为 14，再乘进入格的地形倍率。共享流场给出到任一可达目标的最小总成本。同成本时选择 ID 较小的下一格。均匀地形按连续可走区间传播，混合地形或过于零碎的地图使用分桶 Dijkstra。两种方式的结果遵守相同规则。
- 目标的下一格为自身，成本为 0。阻挡、不可达和越界的 `next` 返回 `CFX_NAV_NONE`。批量查询允许同一数组原地更新，输入与输出部分重叠不受支持。`path` 返回包含首尾的总长度，可以用 `NULL,0` 先询问长度。返回 0 表示无路，负数表示调用错误。
- `next_map`、`cost_map` 和 `direction_map` 是借用的只读指针。地图变化后必须重新获取。方向图每格一个字节，`dx = int(code % 3) - 1`、`dy = int(code / 3) - 1`，4 表示静止，用成本表区分到达和无路。`directions` 已将斜方向归一化。
- `build` 成功后重置人群和步数，`patch`、`retarget` 保留人群和步数。把同帧变更合并为一批。同步编辑不允许封住目标。失败的编辑留下旧状态。版本号仅用于当前实例识别地图变化。

## 独立目标与共享流场

`cfx_nav_path` 沿共享流场读取路径，适合许多角色奔向同一组目的地。遇到玩家点击地面、NPC 临时去捡物品等独立目标，使用 `cfx_nav_find_path`。该函数在现有地图上执行反向 A*，即使角色所在区域无法到达共享出口，也能查询同一房间的其他格子。地形成本和斜穿限制与共享流场一致，等价路线的选取顺序可能不同。

游戏只需要独立目标时，使用 `CFX_NAV_QUERY_ONLY` 并令 `volume_side=0`，可组合四向和地形标志。建图时目标数量必须为 0。地图只存每格一个字节的地形，2560 × 1440 网格的地形数据占 3,686,400 字节。每批障碍或地形编辑先完整校验，随后原地应用，耗时随编辑条数增长。该模式支持 `build`、`patch`、`stats` 和独立查询。共享流场指针为空，`next` 返回 `CFX_NAV_NONE`，共享目标和密度操作返回 `CFX_NAV_NOT_READY`。普通地图同样支持独立查询。

```c
cfx_nav* nav = cfx_nav_create(width, height, CFX_NAV_QUERY_ONLY, 0);
if (!nav || cfx_nav_build(nav, tiles, 0, NULL, 0) != CFX_NAV_OK) {
    cfx_nav_destroy(nav);
    return -1;
}
// 在场景中复用 nav，退出时调用 cfx_nav_destroy(nav)。
```

在搜索前，库先检查两种由直线和斜线组成的路线。只有每个进入格的成本倍率均为 1，且每一步均合法时，才直接返回这条达到理论下界的路线。四向地图对应横向与纵向的两种顺序。未找到这样的路线时继续完整的 A*。

```c
// 加载时按每个并发查询线程分配工作区，游戏循环中重复使用。
cfx_nav_query* query = cfx_nav_query_create(8192);
uint32_t path[256], cost;
int len = cfx_nav_find_path(nav, query, start, destination, path, 256, &cost);
// len > 0 时保存了前 min(len,256) 格，len == 0 表示无路。
// len == CFX_NAV_LIMIT 表示发现的格子数超出工作区，可换更大的工作区重试。
cfx_nav_query_destroy(query);  // 场景退出时
```

工作区容量按搜索发现的不同格子数计算，上限为 16,777,216。每格约占 32 到 36 字节，8192 格约 256 KiB。容量覆盖整张地图时不会因节点限额中断。实际耗时还取决于地形和障碍。查询期间同一地图允许多个独立工作区并发读取，地图写入与销毁必须等待所有读者退出。C# 对应 `NavGrid.Query` 和 `FindPath`，JavaScript 对应 `reserveQuery` 和 `findPath`。这两种包装器会把容量不足报告为异常。

### 将一条长路线分到多个游戏帧

一条搜索独占一个工作区。下面的 `rc` 保存在游戏任务中。先提交一次，再在后续每帧调用一次推进函数。每个工作单位检查一次直达路线的移动，或从 A* 队列中取出一个顶点并处理邻接边。堆操作、哈希查找和系统调度会影响实际时间。

```c
int rc = cfx_nav_query_begin(nav, query, start, destination);
if (rc == CFX_NAV_OK) rc = CFX_NAV_MORE;

// 每帧执行一次。结果可重复读取，也可只取前几个格子。
if (rc == CFX_NAV_MORE) rc = cfx_nav_query_pump(nav, query, 128);
if (rc == CFX_NAV_OK) {
    uint32_t prefix[16], cost;
    int len = cfx_nav_query_result(nav, query, prefix, 16, &cost);
    // len 含首尾，最多写入 16 个格子。len == 0 表示无路。
}
```

地图被修改或传入另一张地图时，继续推进或读取会得到 `CFX_NAV_STALE`。这时应使用角色当前格子重新提交。分帧建图在提交完成前一直允许查询原地图。搜索未完成时读取结果会得到 `CFX_NAV_BUSY`。同一工作区成功开始新搜索或发起同步查询会替换旧搜索。丢弃任务时可直接复用或释放工作区。工作区不持有地图指针。

| 语言 | 轻量地图 | 分帧搜索 | 失效处理 |
| --- | --- | --- | --- |
| C# | `NavFlags.QueryOnly`，传空目标数组 | `BeginQuery`、`PumpQuery`、`QueryResult` | `NavException.Code == NavGrid.Stale` |
| Rust | `QUERY_ONLY`，目标为 `&[]` | `Query::begin`、`pump`、`result` | `Err(STALE)`，流场视图为空切片 |
| JavaScript | `QUERY_ONLY`，可省略目标 | `beginQuery`、`pumpQuery`、`queryResult` | `error.code === STALE` |

上述三个包装器的推进方法都在搜索完成时返回真。JavaScript 的一个 `NavGrid` 默认持有一个工作区，自动分配的容量为 8,192 和总格数中的较小者。调用 `reserveQuery` 替换工作区时也会清除前一次搜索。

## 首次建图与整图切换

1.1 增加两个 C 接口，保留同步 `cfx_nav_build`。使用新接口时请配套 1.1 的头文件、库和绑定。以下流程适用于共享流场，创建时设 `volume_side=0` 并关闭 `QUERY_ONLY`。各次调用都会复制传入的数据，游戏可以复用上传缓冲。

1. 在场景加载期调用 `cfx_nav_reserve_updates(nav, max_edits, max_goals)`。它会预分配两张地图和输入缓冲。未预留时，第一次提交可能承担分配开销。
2. 调用 `cfx_nav_begin_build(nav, goals, goal_count)`。从格子 0 开始，用 `cfx_nav_write_tiles(nav, first, bytes, count)` 连续写入非空块。每格一个字节，行尾不含填充。每次成功后将 `first` 增加 `count`。顺序、长度或地形错误可从原偏移重试。总长度须等于宽乘高。
3. 数据齐全后按帧调用 `cfx_nav_pump(nav, units)`。返回 `CFX_NAV_MORE` 时继续推进，返回 `CFX_NAV_OK` 后读取新图。过早推进会返回 `CFX_NAV_NOT_READY`，仍可继续上传。目标被墙覆盖时求解终止，旧图保留。可在任一阶段用 `cfx_nav_cancel_update` 放弃，首次提交前各地图指针均为空。

| 游戏端 | 准备工作 | 上传与求解 |
| --- | --- | --- |
| [C99](examples/game.c) 或 [Python](examples/game.py) | `cfx_nav_reserve_updates` | `cfx_nav_begin_build`、`cfx_nav_write_tiles`、`cfx_nav_pump` |
| [C#](examples/Game.cs) | `ReserveUpdates` | `BeginBuild`、`WriteTiles`、`Pump` |
| [Rust](examples/game.rs) | `Grid::for_loading` 或 `reserve_updates` | `begin_build`、`write_tiles`、`pump` |
| [JavaScript](examples/game.mjs) | `reserveUpdates(edits, goals, chunkBytes)` 也会预留 Wasm 上传区 | `beginBuild`、`writeTiles`、`pump` |

示例用循环跑完整个测试。游戏可以每帧只上传一个块，或在本帧剩余的时间内多次推进。可从每块 16,384 字节、每次推进 2,048 个工作单位开始测量。分帧会增加调用次数，总耗时和单次延迟应分别评估。同步和分帧都需要宿主协调读写。

## 动态地图的两种更新方式

当地图有共享目标且 `volume_side=0` 时，同步 `cfx_nav_patch` 检查受影响的边和依赖链，存在等长替代路径时保留原成本。靠近出口、关闭唯一通道或大范围降价都可能改变大量最短路。对这类变化可在加载时准备第二张网格，按游戏帧分批重建。新墙对角色碰撞的即时阻挡由游戏处理，重建完成前查询仍使用旧图。

```c
// nav 是已 build 的纯寻路句柄。加载阶段预留 64 条编辑和 4 个目标。
int rc = cfx_nav_reserve_updates(nav, 64, 4);
cfx_nav_edit door = {225, 1};
if (rc == CFX_NAV_OK) rc = cfx_nav_begin_update(nav, &door, 1, NULL, 0);
if (rc == CFX_NAV_OK) rc = CFX_NAV_MORE;
// 将 rc 保存在场景状态中。后续每帧只执行下面一行。
if (rc == CFX_NAV_MORE) rc = cfx_nav_pump(nav, 2048);
```

`pump` 的一个工作单位可访问一个格子、处理一次区间连接、跳过一个空桶、应用一次修改、初始化一个目标或复制或清空最多八个格。工作量上限不保证墙钟延迟。纯寻路网格的地形、方向、下一格、代价与预留队列共约 14 字节/格，双缓冲约 28 字节/格。目标、编辑、句柄、分配器和临时构建内存另计。输入超出预留容量时可能扩容。重建中再次提交修改会返回 `CFX_NAV_BUSY`。可以暂存新变更，完成后再提交。

静态地形上反复调用 `cfx_nav_retarget` 时，小批量目标可以复用上一次求解记录的区间连接。地图编辑和整图提交会使旧连接失效。关闭唯一出口等大范围编辑可能触发完整求解。

## 可选的区域人群模型

`volume_side=0` 只启用精确寻路。正数表示同时启用区域密度，建议从 8、16、32 做实测。每个方块内按四向连通、可达性、地形和目标拆开，流量只能沿真实可通行、势能下降的边流动。分区越大，区域内混合越明显。即使设成 1，也与仓库中逐格 SIMD 流体的转向和吸收公式不同。逐格查询的路径成本和下一格仍使用完整分辨率。

- `spawn` 会把质量加到该格所属区域。点源稀疏且区域数至少为 256 时只推进活跃区域。活跃区域超过 1/8 或均匀注入后切换到完整扫描。`spawn_uniform` 按最小成本筛选可达非目标格，随后按区域混合。单格区域按成本二分，较大区域可用累计直方图精确计数，范围太宽时回退到逐格筛选。阈值只约束注入位置。总注入量上限为 `1e12`。
- `step` 的速度以每步未加权格长计，范围为 `(0,1]`。可以用固定时间步并将游戏速度换算为格长。`congestion` 设置密度减速和最小移动比例，默认 0.075 和 0.25。低速狭道可通过游戏自己的标定来设置。
- `sample` 返回实际写入数量，上限为容量和剩余质量四舍五入值中的较小者。每个点是格坐标系中的一对 float。点用于预览，不保留身份。`density` 可以只取指定格的平均值。`stats` 提供地图版本、区域数、步数、注入、剩余和到达量。
- 在场质量单独计量，使用补偿求和。剩余量下降到近期峰值的 1/1024 时会额外扫描一次区域以减少舍入误差。区域质量用 double 保存，公开的单格密度为 float。极小尾流会逐渐衰减，游戏可以自行选择结束展示的阈值。
- 带密度的句柄编辑地图或改目标时会整体重建区域。旧区域的质量按剩余面积分配，整块被覆盖时沿旧通路寻找最近的存活格。若所有旧通路都失效且有质量无法安置，会拒绝变更。现有质量被隔断后保持在不可达区域，恢复连通后可继续流动。
- 纯寻路和人群模式都使用调用方给定的缓冲区。输入输出指针及长度必须有效。相互独立的句柄可分线程处理。同一句柄的写操作必须由调用方与其他读写互斥。不要在另一个线程使用借用指针时替换地图或销毁句柄。

## 游戏任务系统

让一个地图实例服务使用相同寻路规则和目标组的角色。批量接口可以从多个线程读取同一张已经完成的地图。为每个任务提供互不重叠的输出范围，等任务全部结束后再执行地图更新。若游戏已经有工作线程，直接向它们派发任务即可。可参考 [百万角色并发查询示例](tests/bench_jobs.cpp)，它还将所有输出与地图逐格核对。

没有现成任务系统的 C++ 游戏可选用 [BatchJobs](examples/batch_jobs.hpp)。该头文件随 CMake 包一起安装，引用它的宿主程序需要 C++17 和线程支持。CMake 项目可以用 `find_package(Threads REQUIRED)` 并链接 `Threads::Threads`。仅调用 C 接口时，SDK 不会创建这些线程。

```cpp
#include <batch_jobs.hpp>
// 场景初始化。6 个执行线程包含调用者，会额外启动 5 个常驻线程。
cfx_example::BatchJobs jobs(6);
// 每次调用都等本批写入结束。三个输出数组分别为 uint8_t、uint32_t、cfx_nav_point。
int rc = jobs.codes(nav, cells, count, codes);
// 也可按需要改用 jobs.next(nav, cells, count, nextCells)
// 或 jobs.directions(nav, cells, count, directions)
```

同一调度器只接受一个调用者。默认每块 16,384 个槽位，较小批次直接在调用线程执行。大批次由空闲线程动态领取，最后一块只处理剩余槽位。第二个构造参数可调整块大小，建议在目标机器与实际负载下实测。构造函数可能抛出参数、资源或线程创建异常，销毁时会等待后台线程退出。

每批达到 4,096 个输入后，可根据抽样的空槽比例、局部性和静止格比例选择查表方式。所有位置仍会检查范围。x86-64 在至少 1,048,576 格的地图上可为分散访问预读方向图。可用 `-DCFX_NAV_PREFETCH=OFF` 关闭预读。运行 `bench_jobs --layouts [地图文件]` 可对照全可达、约 25% 空槽、随机全图和行序四种输入。

在格子和地图版本都没变化时，角色可以沿用当前导航结果。若游戏已经维护了本帧换格的 ID 列表，可直接对这部分角色查询。地图版本变化或分帧更新生效后，重新获取地图指针并刷新相关结果。每个角色是否到达目标、什么时候移动到下一格、连续移动中的碰撞与避让都由游戏判定。

可直接使用 [C++ 换格缓存](examples/heading_cache.hpp)。游戏维护稳定的角色槽位和每个槽位当前的格子编号。每帧在地图更新后调用一次 `update`。首次调用和地图版本变化会刷新全体，普通帧只处理变化列表，空列表也会检查地图版本。

* `CodeCache` 接受 `cfx_nav_move{slot, cell}` 列表，保留单字节方向码。每百万槽位占 1 MB。可将方向码映射到 9 个预设动画或移动方向。
* `HeadingCache` 接受变化的槽位下标，保留归一化单位向量。每百万槽位占 8 MB。若移动系统已有槽位和格子对，调用 `update_moves(cells, moves, count)`。保持 `cells` 同步，以便版本变化时刷新全表。

```cpp
#include "heading_cache.hpp"
// 场景加载时创建一次，nav 句柄须比 cache 存活得更久。
cfx_example::HeadingCache cache(nav, maxActors);
// 移动处理后，cells 长度为 maxActors，changed 保存本帧变化的槽位下标。
if (cache.update(cells, changed, changedCount) == CFX_NAV_OK) {
    const auto& headings = cache.headings();
    // 按槽位读取 headings[i].x 和 headings[i].y
}
```

若只需方向码，C 及各语言绑定可以直接使用以下接口。先以当前全体格子初始化，再传入本帧的变化列表。地图版本变化、重新排序或漏记事件后须重新做一次全量查询。

| 接入方式 | 全量方向码 | 更新一批槽位 |
| --- | --- | --- |
| C、C++、Python ctypes | `cfx_nav_direction_codes` | `cfx_nav_update_codes` 与 `cfx_nav_move` |
| C# | `DirectionCodes` | `UpdateCodes` 与 `NavMove[]`，可传有效数量 |
| Rust | `codes` | `update_codes` 与 `&[ActorMove]` |
| JavaScript | `directionCodes` | `updateCodes` 与 `Uint32Array`，按槽位、格子交替排列 |

输出缓冲区由调用方持有。任一槽位越界时整批失败，原有方向码保持不变。同一槽位多次出现时取最后的格子。方向码为 0 到 8，横向偏移为 `code % 3 - 1`，纵向为 `floor(code / 3) - 1`。展开为单位向量时，斜向分量乘以 `1/sqrt(2)`。方向码 4 表示静止，包括终点、障碍、不可达和空槽，可用 `next` 区分终点与不可达。

生成、换格、传送、销毁和槽位复用都要记录。空槽填 `CFX_NAV_NONE`，同一槽位可重复出现。变更列表漏记或数组整体重排时先调用 `invalidate()`。更换地图句柄或槽位总数时重新创建缓存。若游戏没有换格事件，先衡量收集列表的成本。批量查询和按变化刷新可直接用 `bench_jobs` 对照测试。

见 [1.1 流场对照与完整数据](../docs/FLOW.md) 和 [1.0 CPU 测试记录](../docs/CFX_NAV_CPU_RESULTS.md)。所有时间都依赖 CPU、编译参数、操作系统负载与地图连通结构。
