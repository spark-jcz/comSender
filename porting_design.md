# 串口协议 v1.1 移植设计与交接文档

> 目标工程：`~/rknn_yolo_project`（RK3588 / Ubuntu 22.04，YOLO 检测 → 串口 → 自研 STM32H743 飞控）
> 参考实现：`~/receive`（协议层与测试程序，已在 `spark-jcz/comSender` 归档）
> 状态：**设计阶段，工程代码一行未改**

---

## 1. 目标

把 `receive/` 里已验证的 74 字节三类帧协议接入 `rknn_yolo_project`，替换现有的 21 字节旧帧，
使视觉端在 460800 波特率下持续输出：心跳 5 Hz、图像 13.8 Hz、航迹按需连发 3 帧。

**不在本阶段范围**：飞控侧解析、视觉算法改动、UDP 视频链路（已完成）。

---

## 2. 协议要点（来自 `comProtocol.md` v1.1）

### 2.1 帧结构（三类帧统一 74 字节）

| 偏移 | 字节 | 内容 |
|---:|---:|---|
| 0–1 | 2 | `A5 DA` |
| 2–3 | 2 | `len = 0x004A` 小端 |
| 4–7 | 4 | `ts_ms` uint32 小端，进程启动起算 |
| 8 | 1 | sender = `0x10` |
| 9 | 1 | receiver = `0x20` |
| 10 | 1 | 类型 `0x01/0x02/0x03` |
| 11–72 | 62 | payload |
| 73 | 1 | checksum = 前 73 字节累加取反加一（整帧求和低 8 位为 0） |

### 2.2 三类 payload

- **0x01 心跳**（200 ms）：`11` status / `12` mode=0xFF / `13-14` seq uint16 / 其余 0
- **0x02 航迹**（连发 3 帧）：`11-12` speed_cms uint16 / `13-72` 5×(float32 x,y,z)，单位 **m**，NED，z 向下正
- **0x03 图像**（13.8 Hz）：`11` valid / `12` confidence 0–100 / `13-28` 四角 int16 LE
  顺序：TL(x,y) TR(x,y) BR(x,y) BL(x,y)，以**画面中心为原点，x 右正、y 下正**，单位像素

### 2.3 status 位

| 位 | 含义 | 置位条件 |
|---|---|---|
| bit0 | 视觉在线 | 进程运行即为 1 |
| bit1 | 航迹装订 | 收到并成功解析航迹后置 1 |
| bit2 | 视频有效 | 有帧到达且非断流 |
| bit3 | 有目标 | 本帧 conf > 0 |

断流时 `status &= 0xF3`（同时清 bit2、bit3）。全亮为 `0x0F`。

### 2.4 单位陷阱（已踩过一次）

坐标是 **m**（float32），速度是 **cm/s**（uint16）。接收侧若要统一到米制，
**只对 speed 除 100，坐标不要动**。

---

## 3. 目标工程现状

### 3.1 关键锚点（`src/yolo_main.cpp`，986 行）

| 行 | 内容 |
|---:|---|
| 43 | `g_serial_baud = 115200` |
| 44 | `g_serial_interval = 30`（配置里实际是 1） |
| 48 | `std::atomic<int> g_output_mode{0}` ← **默认 0 = 字符模式** |
| 287–294 | 创建 `serialReadLoop` 线程，打印"发送 0x11 切换" |
| 305–323 | 无帧看门狗，5 秒无帧 `_exit(0)` |
| 338–340 | `serial_frame_count % g_serial_interval` 节流后调 `writeSerialDetection` |
| 589 | `coord_y = cy_origin - img_cy`（**向上为正**，仅 debug 打印用） |
| 794–851 | `writeSerialBinary()` 旧 21 字节帧 |
| 818–835 | `sendFrame()` 单次 `::write(21)` + `tcdrain` |
| 880–892 | `baudToConstant()`，**已支持 B460800** |
| 894–938 | `openSerial()`，`O_NONBLOCK` + `VMIN=0/VTIME=0` |
| 948–956 | `writeSerialLine()` 文本输出 |
| 958–984 | `writeSerialDetection()`，按 `g_output_mode` 分流 |

### 3.2 三个必须先解的坑

**坑 1：CMake 只启用 C++**

`CMakeLists.txt:2` 是 `project(rknn_yolo_project LANGUAGES CXX)`。
直接加 `com_proto.c` 会报 `Cannot determine link language`。
→ 改成 `LANGUAGES C CXX`，并在两个头文件加 `extern "C"` 守卫。

**坑 2：默认是字符模式，不删就不输出**

`g_output_mode` 初值 0，`writeSerialDetection` 因此走文本分支。
旧设计靠飞控发 `0x11` 切换，新协议是**单向**的，没有这个命令。
→ 整套 `g_output_mode` / `serialReadLoop` / `writeSerialLine` / 文本分支全部删除。

**坑 3：看门狗会杀掉整条链路**

`305-323` 在断流 5 秒后 `_exit(0)`。这样飞控看到的是"全部失联"，
而不是协议 6.3 设计的"链路活、视觉瞎"（`0x0F → 0x03`）。
→ 断流时不清退出，改为标记 `video_alive=false`：清 bit2/bit3、停发图像帧、心跳继续。

### 3.3 可复用的既有事实

- 检测框**已是原图像素坐标**（`rknn_yolo_infer.cpp:701-710` 按 `orig/input` 反算），轴对齐 `cv::Rect`
- `baudToConstant()` 已支持 `B460800`，只需改配置
- 源分辨率 1920×1080 → 四角最大 ±960/±540，`int16` 安全

---

## 4. 已确认的决策

| 项 | 结论 | 说明 |
|---|---|---|
| 输出模式 | 只保留字节流 | 删除字符模式与模式切换线程 |
| 多目标 | 取 confidence 最高者 | 演示场景单目标；误识别多框时取最大 conf |
| `valid` 字段 | 按协议填 | 业务判定只用 `confidence`，无目标时 conf=0 |
| 航迹接收 | UDP:5005 直解 | 格式 `type=0x06` + uint32 LE len + UTF-8 JSON（依据 `subscribe.py`） |
| 航迹去重 | payload 哈希 + **10 秒时间窗** | **不能永久去重**，见下 |
| 陈旧超时 | `target_stale_ms = 200` | 待真机调整 |

### 4.1 为什么不能永久哈希去重

演示航迹每次起飞都一样，而进程跨飞行周期不重启。
永久去重会把第二次起飞前的装订**直接吞掉**，飞控收不到新航迹。

时间窗方案：内容相同但距上次**真正发送**超过 10 秒 → 认为是新的一次装订，照发。

余量极大：同一次装订的重复包是毫秒~秒级，两次飞行之间是分钟级。

**关键细节**：`last_send_ms` 只在真正发送时更新，收到重复包时不能刷新，
否则窗口会被连续广播无限滑动。

---

## 5. 工作包

### A. 协议层接入

```
src/com_proto.h   src/com_proto.c   src/json_lite.h   src/json_lite.c
```

改动：
1. `CMakeLists.txt:2` → `LANGUAGES C CXX`
2. `CMakeLists.txt:53-58` 的 `add_executable(rknn_yolo_detector ...)` 加 4 个源文件
3. `com_proto.h` / `json_lite.h` 加守卫：

```c
#ifdef __cplusplus
extern "C" {
#endif
... 原有内容 ...
#ifdef __cplusplus
}
#endif
```

4. C 标准建议显式指定 `set_source_files_properties(... PROPERTIES C_STANDARD 99)`

**不裁剪** `com_parse_*` / `com_rx_*`：约 1 KB 内存，留着可做板上自检。

### B. 串口层改造

1. `detector_config.txt:42` → `serial_baud=460800`（`serial_interval` 废弃）
2. `write_all()` 移植（`tx_test.c:147`），**必须补 EAGAIN 处理**：
   工程串口是 `O_NONBLOCK`，缓冲区满时 `write` 会返回 `EAGAIN`，
   原实现只处理了 `EINTR`，遇到 `EAGAIN` 会当错误直接丢弃整帧。
   → 加 `poll(POLLOUT)` 等待重试，或临时切回阻塞模式。
3. 每帧不再 `tcdrain`：74 字节在 460800 下需 1.6 ms，
   每帧都 drain 会拖慢 13.8 Hz 节拍。只在退出时 drain。
4. 删除 `writeSerialLine` / `writeSerialBinary` / `serialReadLoop` / `g_output_mode` /
   `writeSerialDetection` 的文本分支

保留改用的：`openSerial()` 结构不变，只把默认波特率改 460800。

### C. 图像帧线程（新增，13.8 Hz）

**周期性线程**，不看有没有新结果——这是与旧实现最大的区别。
旧实现是"有结果才发"，新协议要求"没目标也发 valid=0"。

共享快照：

```cpp
struct TargetSnap {
    com_box box;
    uint8_t conf = 0;      // 0 = 无目标
    int64_t stamp_us = 0;  // 写入时刻
};
std::mutex              g_snap_mutex;
TargetSnap              g_snap;
std::atomic<uint8_t>    g_status{0};
std::mutex              g_wr_mutex;   // 保护所有串口写
```

线程体：

```
每 72.46 ms:
  lock(g_snap_mutex)
    if now - snap.stamp_us > target_stale_ms → valid=0, conf=0
    else                                        → valid=1, 用 snap.box / snap.conf
  unlock
  com_pack_image(f, now_ms(), valid, conf, valid ? &box : NULL);
  lock(g_wr_mutex); write_all(fd, f, 74, 0); unlock
```

**节拍用"下一次时间点累加"，不用 sleep(72ms)**，否则每轮误差会累积。

**四角换算**（在 main 线程收到结果时做，不在发送线程做）：

```cpp
const int ox = frame.cols / 2;
const int oy = frame.rows / 2;
box.tl = { bbox.x - ox,               bbox.y - oy               };
box.tr = { bbox.x + bbox.width - 1 - ox, bbox.y - oy            };
box.br = { bbox.x + bbox.width - 1 - ox, bbox.y + bbox.height - 1 - oy };
box.bl = { bbox.x - ox,               bbox.y + bbox.height - 1 - oy };
```

用 `x+w-1` 而不是 `x+w`，与 `cv::Rect` 的闭区间语义一致。
两侧解读必须统一，否则差 1 像素（影响很小，但要在协议文档里写清）。

`conf = round(confidence * 100)`，钳到 `[0,100]`。
注意 C 的 `lround` 是远离零舍入，与 `(uint8_t)` 截断差 1。

### D. 心跳线程（新增，200 ms）

照搬 `tx_test.c:178` 的 `heartbeat_thread()`，改用 `std::thread` + `std::this_thread::sleep_until`。
每帧读 `g_status`（atomic），持 `g_wr_mutex` 写。

### E. 航迹接收（新增，UDP 直解）

UDP 报文格式（依据 `subscribe.py`）：

```
[0]        type = 0x06
[1..4]     length uint32 LE
[5..5+len] UTF-8 JSON: {"speed":2.0,"waypoints":[[x,y,z] ×5]}
```

处理流程：

```
recvfrom() 阻塞
  → 校验 type == 0x06 且 len 合理
  → jl_parse_waypoints(text, &jw)
  → 校验 jw.n_wp == 5，否则丢弃并打日志
  → speed_cms = round(speed * 100)，钳到 uint16
  → com_pack_waypoints(frame, 0, speed_cms, wp)   // ts 填 0，不参与比较
  → h = fnv1a64(&frame[11], COM_PAYLOAD_LEN)      // 只哈希 62 字节 payload
  → if (h == last_hash && now_ms() - last_send_ms < 10000) 丢弃
  → last_hash = h; last_send_ms = now_ms();
  → 持 g_wr_mutex 连发 3 帧（整段持锁，中间不插其他帧）
  → g_status |= COM_ST_WAYPOINT_LOADED
```

哈希对象是**打包后的 payload**，不是 JSON 原文。
这样空格、字段顺序、`2` vs `2.0` 的写法差异都不会误判为"内容更新"。

`fnv1a64()` 目前在 `tx_test.c:266` 是 `static`，需提升为公共函数（放 `com_proto` 或新建小模块）。

**复用方式**：把 `poll_waypoints()`（`tx_test.c:287`）拆成两层——

- `wp_apply_json(const char *text, size_t len)`：解析 + 哈希 + 连发（UDP 与文件两条路共用）
- `wp_read_file(const char *path)`：读文件后调上面（保留给 `subscribe.py` 兜底）

文件签名层（`get_sig`/`sig_equal`）在 UDP 直解下**不需要**——每个 `recvfrom` 返回本身就是事件。

### F. 看门狗改策略

`305-323` 现在断流就 `_exit(0)`。改为：

- 断流 → `g_status &= 0xF3`、停发图像帧、心跳继续
- 只有收到退出信号时才走原有 `_exit` 兜底
- 增加日志：`[WATCHDOG] 视频断流 Ns，已降级为心跳保活`

风险：capture 线程可能永久阻塞在 gstreamer 里，进程不退出。
这正是我们要的（心跳保持），但需要确认 `no_show=1` 头less 模式下没有别的卡死点。

### G. 配置项

```ini
serial_port=/dev/ttyS9
serial_baud=460800          # 原 115200
frame_hz=13.8               # 新增，替代 serial_interval
target_stale_ms=200         # 新增
wp_udp_port=5005            # 新增
wp_dedup_window_sec=10      # 新增
```

删除：`serial_interval`。若仍读旧键，忽略并打一条警告。

---

## 6. 线程与时序

| 线程 | 周期 | 职责 | 共享状态 |
|---|---|---|---|
| main | 事件驱动 | 取最新结果、算四角、刷新快照、显示 | 写 `g_snap` |
| capture | 源帧率 | 采集 | `input_queue` |
| detector ×1 | ~10 Hz | 推理 | `result_queue` |
| **img_tx**（新） | 72.46 ms | 打包图像帧 | 读 `g_snap`、`g_status` |
| **hb_tx**（新） | 200 ms | 打包心跳 | 读 `g_status` |
| **wp_rx**（新） | 阻塞 | UDP → 航迹帧 | `last_hash`、`last_send_ms` |

写串口的三条路径（img/hb/wp）**必须共用 `g_wr_mutex`**，
否则航迹连发 3 帧会被心跳插进去，破坏背靠背时序。

带宽核算：`(13.8 + 5) × 74 ≈ 1.4 KB/s`，460800 的占用约 3%，不会成为瓶颈。

---

## 7. 从 `tx_test.c` 搬哪些代码

| 行 | 函数 | 处理方式 |
|---:|---|---|
| 59 | `mono_us()` | 改用 `std::chrono::steady_clock` |
| 110 | `open_serial()` | 工程已有 `openSerial()`，只改默认波特率 |
| 147 | `write_all()` | 搬，**补 EAGAIN 处理** |
| 178 | `heartbeat_thread()` | 搬，改 `std::thread` |
| 266 | `fnv1a64()` | 提升为公共函数 |
| 287 | `poll_waypoints()` | 拆成 `wp_apply_json` + `wp_read_file` |
| 210/217 | `sig_equal` / `get_sig` | **不搬**（UDP 直解不需要） |
| 380/432/506/536 | `make_box` / `run_once` / `usage` / `main` | 不搬，测试专用 |

---

## 8. 验证计划

| 阶段 | 内容 | 判据 |
|---|---|---|
| 1 | 编译 | 零 warning |
| 2 | 只跑心跳（先不启用图像线程） | 串口助手看到稳定 200 ms 一个 `01` 帧 |
| 3 | 启用图像线程 | `rx_mon` 统计：图像 ~13.8 Hz、坏帧 0、重同步 0 |
| 4 | y 轴极性 | 目标置画面下方，`y_TL`/`y_TR` 为正 |
| 5 | 断流 | 停 relay，5 秒后 `0x0F → 0x03`，心跳不中断 |
| 6 | 航迹 | 模拟总控机发 UDP，抓 3 帧；10 秒内重发同内容应被丢弃 |
| 7 | 对接仿真机 | 三类帧同时可见，字段全部对得上 |

回归工具：`~/receive/rx_mon`（抓串口二进制后 `rx_mon -p - < uart.bin`）。
`~/receive/tx_test` 保留作协议层回归基准，不受移植影响。

---

## 9. 未决事项

1. `target_stale_ms = 200` 是按 10 Hz 推理估的，需实测调整
2. UDP 的 `type=0x06` 与端口 5005 需与总控机确认是否定稿
3. 总控机是否会**连发**同一包（影响 10 秒窗口是否够）
4. 旧 21 字节协议是否需要保留兼容（建议不保留，飞控同步升级）

---

## 10. 交接提示（给新会话）

开工顺序：**A → B → D →（C + F）→ E → G**。

理由：A/B/D 只涉及心跳，不碰坐标，能最快验证 460800 与 74 字节帧在真链路上成立；
C 涉及坐标符号，是唯一可能"看起来通了但控制方向反了"的部分，要单独验；
E 依赖总控机确认。

必读文件：
- `~/rknn_yolo_project/comProtocol.md`（协议权威定义）
- `~/receive/com_proto.h`（帧常量与结构体）
- `~/rknn_yolo_project/src/yolo_main.cpp:794-984`（现有串口实现）

改动红线：
- 不动 `.bashrc` 里 RMW/profile 相关行
- 不动板子系统配置
- 视觉算法与 UDP 视频链路不改
