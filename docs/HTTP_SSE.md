# CFX-Nav 本机 HTTP 和 SSE 接口

游戏进程可以直接调用 [CPU SDK](../sdk/README.md)。这份接口供演示页、调试工具和单独的可视化客户端使用。两个演示服务各自持有一个场景，连接同一个端口的客户端共享地图、暂停和速度状态。服务没有账号或会话隔离，建议只在可信本机回环地址运行。

## 启动与订阅

在完整 Windows 包的根目录运行以下命令。选择一个端口即可。流体程序启动时读取 [ui.html](../pathfinder/native/ui.html)。

```powershell
# 默认逐格模型
.\poc_fluid\build\fluid_serve.exe 8940 ultra600x fine
# 也可在另一个端口启用区域近似
.\poc_fluid\build\fluid_serve.exe 8941 ultra600x volume
# 逐实体模拟
.\pathfinder\native\build\cfx-nav.exe -serve 127.0.0.1:8937
```

在对应端口打开 `GET /`。同源脚本可以用 `EventSource` 接收 `text/event-stream` 消息，每条 `data` 是一个 JSON 对象。每个客户端在初次连接、地图变化和重新连接时都需要带地图的快照。断线后重新缓存地图和区域表。以服务最新推送为准，慢客户端允许跳过中间帧。暂停时没有周期性新快照也属正常。

```js
const feed = new EventSource("/stream");
feed.onmessage = ({data}) => {
    const m = JSON.parse(data);
    if (m.stats) console.log(m.stats.scenario, m.t, m.stats.alive, m.stepMs);
};
async function control(path) {
    const response = await fetch(path, {method: "POST"});
    const payload = await response.json();
    if (!response.ok || !payload.ok) throw new Error(payload.error || response.statusText);
    return payload;
}
// 页面退出时调用 feed.close()
```

## 控制请求

以 POST 发送，参数放入查询字符串，空请求体即可。成功响应含 `{"ok":true}`，非法参数通常返回 HTTP 400。暂停和解除限速都是切换操作，避免自动重试。编辑和切场后的前端数据以其后的 SSE 消息为准。

| 请求 | 含义 |
| --- | --- |
| `/api/scenario?name=rooms2k` | 重建场景并恢复初始人数或质量 |
| `/api/mode?m=flow` | 逐实体服务支持 `flow`、`classic`、`closed`。流体服务仅支持 `flow` |
| `/api/pause` | 切换暂停，响应含 `paused` |
| `/api/speed?x=1` | 推荐范围 0.25 到 32。逐实体服务会将有限数值截到范围内，流体服务拒绝越界值 |
| `/api/uncapped` | 切换解除限速，响应含 `uncapped` |
| `/api/clear` | 清空场内实体或质量，保留地图 |
| `/api/inject?n=500` | 增加实体或注入质量，默认 500，单次 1 到 1,000,000。流体累计注入上限为一亿 |
| `/api/wall?x=10&y=12&r=1&b=1` | 画墙用 `b=1`，擦除用 `b=0`。格坐标从零开始，半径 1 到 64。流体会拒绝覆盖目标或无法安置质量的操作 |

共有场景为 `rooms2k`、`open2k`、`maze2k`、`extreme2k`、`mega30x`、`ultra600x`。后两张大图在流体服务中分别初始注入 50,000 和 1,000,000 质量。用 `volume` 启动时仅这两张大图启用区域近似，切回小图会自动使用逐格模型。`oppose2k` 和 `cross2k` 仅适用于逐实体服务。

## 通用快照

- `engine` 为 `native` 或 `fluid`。`gw`、`gh` 为网格宽高。`mapVer` 的有效范围是本次服务进程。`map` 是按行排列的 Base64 字节串，长度应为 `gw * gh` 个解码字节，非零表示障碍。后续同版本帧可以省略地图。
- `mode`、`speed`、`paused`、`uncapped` 是当前控制状态。`t` 为模拟步数，切场可归零。`stepMs` 是求解耗时，单位毫秒。`simFps` 是模拟步率。页面绘制次数和接收帧间隔需要在客户端单独计量。
- `stats` 提供 `scenario`、`tick`、`alive`、`arrived`、`csr`、`gx` 和 `gy` 等字段。`csr` 以百分数表示。流体的 `alive` 和 `arrived` 为取整显示值，精确统计使用 `mass`、`arrivedMass` 和 `spawned`。部分仅适用于独立实体的指标在流体服务中为 `null`。
- 流体还会发送 `solver`、`volumeSide`、`regionCount`、`sampleCount`、`previewMs`。逐实体服务可选发送 `heat` 字节图和 `corr` 走廊覆盖层。每条走廊为六个小端有符号 32 位整数，依次为 `x0,y0,x1,y1,kind,alive`。大图和部分模式会省略覆盖层。

## 完整坐标与紧凑坐标

`GET /stream` 返回完整坐标。`pos` 是 Base64 编码的小端 float32，按 `x0,y0,x1,y1,...` 交错，单位为网格长度。`st` 是每点一个状态字节。每帧最多展示 130,000 点。坐标长度应当等于状态字节数的八倍。逐实体状态字节的高四位为场编号，位 0 表示在走廊内，位 1 表示深度受困。流体采样点的状态全部为零，帧间没有固定身份。

`GET /stream?format=regions1` 在区域模型可用时输出紧凑帧。其他模式继续使用完整格式。客户端必须根据每帧实际的 `encoding` 判断解码方式。

1. 收到带地图且 `encoding === "regions1"` 的消息时，解码 `starts` 为 `regionCount+1` 个小端 uint32，解码 `dictionary` 为小端 float32 坐标对。偏移量以点为单位，首项为零，单调不减，末项等于坐标对数。
2. 每帧将 `runs` 解码成 `regionCount` 个小端 int32。依次访问每个区域，正数表示从该区域的字典起点复制指定数量的点。负数表示从本帧 `pos` 中顺序读取绝对值个补充坐标对。零表示该区无点。
3. 每个正数不得超过对应区域的字典长度。所有坐标须为完整的 XY 对，所有补充点须恰好耗尽，输出数量等于 `sampleCount`。状态字节全部置零。若版本或长度不匹配，丢弃当前消息并重连，重新获得完整地图与字典。

实现与验证可参考 [浏览器解码](../pathfinder/native/ui.html)、[快照对拍](../poc_fluid/audit_regions.py) 和 [真实 Chromium 测试](../poc_fluid/audit_browser.py)。
