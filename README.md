# CFX-Nav · CPU 网格寻路与群体模拟

CFX-Nav 是一个独立的 C++17 网格算法库，公开 C99 接口。可以在游戏进程中直接使用，无需启动服务。多名角色共享目标时复用最短路表，单个角色前往任意位置时使用独立寻路。两个可选演示服务共用 HTTP/SSE 网页。

[游戏接入](sdk/README.md) · [C 接口](sdk/include/cfx_nav.h) · [流场实测](docs/FLOW.md) · [HTTP/SSE 协议](docs/HTTP_SSE.md) · [已发布版本](https://github.com/Genhutao/CFX-Nav/releases/latest) · [MIT 许可证](LICENSE)

主分支 SDK 1.1.0 支持分块上传、首次分帧建图和运行中整图切换。已有 1.0.0 发布包可继续使用原接口。使用新接口时，请从主分支重建对应库和绑定。

在 i5-12400F 上，256 × 144 门墙图的 64 个角色共用目标时，建场加整批查询的中位数为 390.1 微秒。开阔地上相同人数的独立 A* 更快。2560 × 1440 实测图首次同步建场为 65.7 毫秒，分帧求解每 2,048 个工作单位的中位数为 4.0 微秒。详情见[同图测试、适用范围与误差](docs/FLOW.md)。

CFX-Nav 采用 [MIT 许可证](LICENSE)，可以用于商业游戏和闭源项目。分发软件副本或实质部分时，请一并保留版权声明和许可声明。第三方组件沿用各自的许可证。

| 使用场景 | 入口 | 能力与限制 |
| --- | --- | --- |
| 玩家点击移动、独立 NPC | `CFX_NAV_QUERY_ONLY` | 每格 1 字节地形。按需计算精确路径，支持限量分帧搜索 |
| 批量寻路、流场、增量修图 | [sdk/](sdk/README.md) | 无渲染、网络和线程池依赖。支持多目标、地形权重与分帧重算 |
| 逐实体仿真、走廊、双向对冲、十字交叉 | `pathfinder/native/` | C++17 + Go/cgo，支持 flow、classic、closed，网页坐标最多显示 13 万个体 |
| 百万质量、单场流体实验 | `poc_fluid/` | 默认逐格精细推进。可为两张大图启用区域近似。网页最多显示 13 万个采样点，点没有持久身份，拥堵时可能重叠 |

## 构建独立 SDK

从仓库根目录运行，需 CMake 3.16 或更新版本、支持 C99 与 C++17 的编译器。以下命令构建静态库和示例并运行回归测试。需要动态库时加上 `-DBUILD_SHARED_LIBS=ON`。

```sh
cmake -S sdk -B out/nav -DCMAKE_BUILD_TYPE=Release -DCFX_NAV_TESTS=ON
cmake --build out/nav --config Release
cmake -E chdir out/nav ctest -C Release --output-on-failure
cmake --install out/nav --prefix out/install --config Release
```

将 `out/install` 加入游戏项目的 `CMAKE_PREFIX_PATH` 后，使用 `find_package(cfx_nav CONFIG REQUIRED)` 和 `target_link_libraries(my_game PRIVATE cfx::nav)`。也可以把 `sdk` 作为子目录加入工程。预编译 Windows 包另含 MSVC 和 MinGW 库，浏览器包提供 WebAssembly 模块。

## 接入游戏

游戏自己维护角色 ID、位置、移动速度、半径和碰撞。需要独立目标时用 `cfx_nav_find_path`，长距离路线可用 `cfx_nav_query_pump` 分帧计算。共享目标时，按目标组建立反向最短路表，每帧将角色的格子编号一次性交给 `cfx_nav_directions` 或 `cfx_nav_next_batch`。大图换目标时，可以给 `cfx_nav_pump` 分配每帧工作量，完成前继续查询旧图。

已有换格事件时，可以在初次建图或地图版本变化后用 `cfx_nav_direction_codes` 初始化，再把本帧变化的槽位和格子交给 `cfx_nav_update_codes`。每个角色只占一个方向字节。参见 [C++ 缓存示例](sdk/examples/heading_cache.hpp)。

若引擎已有任务系统，可以将格子列表拆成互不重叠的批次并行读取。没有任务系统的 C++ 客户端可以使用 [BatchJobs](sdk/examples/batch_jobs.hpp)，默认每块 16,384 个槽位，调用线程也会参与计算。

* [C](sdk/examples/game.c)、[C++](sdk/examples/steering.cpp)、[C#](sdk/examples/Game.cs)、[Rust](sdk/examples/game.rs)、[JavaScript / WebAssembly](sdk/examples/game.mjs)、[Python](sdk/examples/game.py)
* Windows 独立构建与测试可运行 `./sdk/build-windows.ps1 -Verify -Benchmark`。编译算法库无需 Go、OpenMP 或显卡。

## 在 Windows 上直接运行

解压完整 Windows 包，在根目录打开 PowerShell，任选一个服务。逐实体演示使用 x86-64-v3，流体演示要求 AVX2 和 FMA。独立算法库没有这些演示专用指令集要求。

```powershell
# 流体网页，默认 ultra600x 和 100 万质量
.\poc_fluid\build\fluid_serve.exe 8940

# 大图区域近似，保留同一网页、HTTP/SSE 和暂停编辑操作
.\poc_fluid\build\fluid_serve.exe 8940 ultra600x volume

# 或使用较小的初始地图
.\poc_fluid\build\fluid_serve.exe 8940 rooms2k

# 逐实体网页，默认 rooms2k 和 closed
.\pathfinder\native\build\cfx-nav.exe -serve 127.0.0.1:8937
```

启动后打开 [流体网页](http://127.0.0.1:8940/) 或 [逐实体网页](http://127.0.0.1:8937/)。按 Ctrl+C 退出。流体服务只监听本机回环地址，启动时读取 `pathfinder/native/ui.html`，也可以将页面放在可执行文件旁。Go 版本将页面嵌入可执行文件，工作目录存在 `ui.html` 时优先读取它。

`volume` 仅对 `ultra600x` 和 `mega30x` 生效，页面会标明“区域近似”。其到达曲线与局部密度可能偏离逐格结果。要复现原始回归请省略第三个参数或使用 `fine`。不要同时启动两个占用相同端口的实例。

演示页使用 `/stream?format=regions1`。区域模式只在地图变化或重连时发送采样坐标表，普通帧发送每区点数和超出表的坐标。逐格和原生服务自动使用完整帧。已有 SSE 客户端可继续使用 `/stream`，字段 `pos` 和 `st` 保持原格式。

## Windows 重建和回归

两个演示需要 Go 1.26.5 或更高、支持 OpenMP 和 POSIX 线程的 x64 MinGW-w64 GCC 和 Python 3。构建脚本默认用 PATH 中的 GCC，也可传 `-ToolchainBin` 指向 MinGW 的 bin 目录。

```powershell
.\build-windows.ps1 -Verify
# 单独跑各项检查
.\pathfinder\native\build\audit_agents.exe
.\pathfinder\native\build\audit_agents.exe --stress
.\pathfinder\native\build\audit_flow.exe --stress
.\pathfinder\native\build\audit_flow.exe --modes
.\poc_fluid\build\audit_base64.exe
.\poc_fluid\build\audit_volume.exe poc_fluid/reference
.\poc_fluid\build\audit_volume.exe --loads
.\poc_fluid\build\audit_fluid.exe --ultra
.\poc_fluid\build\audit_fluid.exe --sweep
python -B poc_fluid/audit_web_runtime.py --benchmark
python -B poc_fluid/audit_web_runtime.py --benchmark --volume
python -B poc_fluid/audit_regions.py --benchmark
# 用实测地图检查百万槽位和建场延迟。导出文件名需尚未使用。
python -B poc_fluid/audit_game_jobs.py --export out/ultra.map
.\sdk\build\shared\bench_flow.exe --full --map out/ultra.map
.\sdk\build\shared\bench_flow.exe --full --stream --map out/ultra.map
.\sdk\build\shared\bench_jobs.exe --layouts out/ultra.map
# 浏览器检查另需 Python Playwright 与 Chromium、Chrome 或 Edge
python -B poc_fluid/audit_browser.py --fluid poc_fluid/build/fluid_serve.exe --native pathfinder/native/build/cfx-nav.exe --threads 6 --ultra --screenshots poc_fluid/build/screens
python -B poc_fluid/audit_browser.py --fluid poc_fluid/build/fluid_serve.exe --threads 6 --ultra --volume
```

`-Verify` 包含 Go 单测、离线仿真和 HTTP/SSE。浏览器测试使用临时端口和独立浏览器，完成后自动退出。网页最多显示 13 万个点。百万条游戏导航查询、逐角色物理仿真和百万质量的近似模型是三种不同负载，见[测试报告](docs/CFX_NAV_CPU_RESULTS.md)。

## 计时和发布

使用完整 Windows 包时，在根目录执行下面的命令即可复测。计时脚本依次测试游戏 SDK、演示地图上的百万条导航查询、逐实体仿真、流体和三种 SSE 传输方式。每轮单独保存原始结果，并汇总为 `summary.md`。`--out` 指定尚未创建的目录。`--summarize` 可以从已有记录重新计算各轮分位数的中位数。

```powershell
python -B tools/measure_cpu.py --out poc_fluid/build/measurement --runs 3
python -B tools/measure_cpu.py --summarize docs/cpu
python -B tools/package_cpu.py --tag local-01 --verify
```

打包脚本使用已生成的二进制文件，需先备齐 MinGW、MSVC、C#、Rust 和 WebAssembly 产物以及 `docs/cpu` 和 `docs/flow` 中的测试记录。它分别生成独立算法包和完整 Windows 包，检查清单中各文件的 SHA-256。加上 `--verify` 会将两个包解压到临时目录，运行示例和回归，另需 Node.js。请为每次发布选择新的标签。

## Linux 源码构建

以下命令从工作区根目录执行，要求 x86-64、现代 GCC、OpenMP、Go 和 Python 3。本次在 Windows 上验收。

```bash
mkdir -p poc_fluid/build pathfinder/native/build
for name in fluid_serve audit_fluid audit_volume; do
  g++ -O3 -std=c++17 -fopenmp -mavx2 -mfma -pthread -Ipathfinder/native \
    "poc_fluid/$name.cpp" pathfinder/native/cfx_extents.cpp -o "poc_fluid/build/$name"
done
(cd pathfinder/native && CGO_ENABLED=1 go test . && CGO_ENABLED=1 go build -o build/cfx-nav .)
OMP_NUM_THREADS=6 ./poc_fluid/build/audit_fluid --ultra
OMP_NUM_THREADS=6 ./poc_fluid/build/audit_volume poc_fluid/reference
OMP_NUM_THREADS=6 python3 poc_fluid/audit_web_runtime.py --benchmark
OMP_NUM_THREADS=6 python3 poc_fluid/audit_web_runtime.py --benchmark --volume
OMP_NUM_THREADS=6 python3 poc_fluid/audit_regions.py --benchmark
```
