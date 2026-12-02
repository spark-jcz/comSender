# 串口协议 v1.1 测试程序

用于在动 `rknn_yolo_project` 之前，先把 **74 字节帧格式**本身验证干净。

协议规格：`../rknn_yolo_project/comProtocol.md`

## 文件说明

| 文件 | 作用 | 是否移植进工程 |
|---|---|---|
| `com_proto.h` / `com_proto.c` | 帧打包 / 校验 / 解析 / 流式接收 | **是**，核心协议层 |
| `json_lite.h` / `json_lite.c` | 航迹 JSON 极简提取 | **是**，读取 `waypoints.json` 用 |
| `tx_test.c` | 发送端测试（模拟视觉端） | 否，只用于测试 |
| `rx_mon.c` | 接收端监视（模拟飞控解析） | 否，只用于测试 |
| `ref_frames.py` | Python 参考帧生成器 + 自动对拍 | 否，仅作交叉验证 |
| `test_waypoints.json` | 示例航迹，数值取自协议文档 3.4 节 | 否 |
| `Makefile` | 编译脚本 | 否 |

`com_proto.c/h` 不依赖任何 Linux 头文件，只用到 `stdio/stdint/string`，
可以原样拷进 `rknn_yolo_project/src/`，在 `CMakeLists.txt` 里加一行即可。

## 编译

```bash
cd ~/receive
make
```

生成 `tx_test` 和 `rx_mon`。若报 `-lm` 相关错误，检查 Makefile 里的 `LDLIBS`。
编译应无任何 warning（`-Wall -Wextra` 全开，必须干净，因为这些文件要移植进工程）。

```bash
make test        # 编译 + 自动对拍，一步到位
```

## 测试步骤（由浅入深，前两步不需要串口）

### 第 1 步：离线核对字节（不碰串口）

```bash
make test
```

这一条会编译、跑 `tx_test --once`，再用 `ref_frames.py --diff` 自动逐帧逐字节比对，
最后打印 `PASS` / `FAIL`。它们由 C 和 Python 各自独立实现，一致就基本证明打包逻辑没错。

手动做也可以：

```bash
./tx_test --once -j ./test_waypoints.json > /tmp/out.txt
python3 ref_frames.py ./test_waypoints.json --diff /tmp/out.txt
```

**注意图像帧的比较前提**：`--diff` 要求两边的 `--scenario` 一致。
`tx_test --once` 默认 `motion`，`ref_frames.py` 默认也是 `motion`，此时不需要额外参数。
若换场景，两边都要带上：

```bash
./tx_test --once -j ./test_waypoints.json --scenario static-down > /tmp/out.txt
python3 ref_frames.py ./test_waypoints.json --scenario static-down --diff /tmp/out.txt
```

场景不同时 0x03 帧的坐标天然不同，**不要直接对比**（早期的版本没有这个参数，
拿默认输出对默认输出，其实一直在比两组不同的框）。

关键几处可以肉眼核对：

| 位置 | 值 | 含义 |
|---|---|---|
| 0–1 | `A5 DA` | 帧头 |
| 2–3 | `4A 00` | len = 74 |
| 4–7 | `D2 04 00 00` | ts = 1234 |
| 8–9 | `10 20` | 视觉端 → 飞控 |
| 10 | `01/02/03` | 帧类型 |
| 73 | 变动 | 校验，整帧 74 字节累加低 8 位必须为 0 |

`ref_frames.py` 支持四个场景，与 `tx_test` 同名同参数，t 取 0 时刻：

| 场景 | TL | BR | conf |
|---|---|---|---|
| `motion`（默认） | (-120, 126) | (120, 261) | 77 |
| `static-right` | (340, -90) | (660, 90) | 77 |
| `static-down` | (-160, 210) | (160, 390) | 77 |
| `static-center` | (-160, -90) | (160, 90) | 77 |
| `none` | — | — | valid=0 |

### 第 2 步：管道流式自测（验证分帧与解析）

```bash
# 抓 5 秒二进制流到文件
./tx_test -p - -d 5 > /tmp/stream.bin

# 用接收端解析（含乱序/重同步逻辑）
./rx_mon -p - < /tmp/stream.bin
```

`rx_mon` 的汇总应**精确等于**：

| 项 | 期望 | 说明 |
|---|---|---|
| 心跳 | 25 | 200 ms 一帧，ts=0…4800 |
| 图像 | 70 | 72.46 ms 一帧，ts=0…5000 |
| 航迹 | **0** | 本步没带 `-j`，默认路径 `~/receive/waypoints.json` 不存在 |
| 接收字节 | **7030** | (25 + 70) × 74，一个字节都不能差 |
| 坏帧 | 0 | 非 0 说明校验或对齐有问题 |
| 重同步丢弃 | 0 | 非 0 说明流里出现了伪帧头 |

两处容易误判成故障的地方：

- **航迹 0 帧是对的**。这步要验证的正是"总控机还没下发航迹时，程序不崩、不发垃圾帧"。
  想看到航迹帧就带上 `-j ./test_waypoints.json`，会变成 3 帧。
- **汇总里"运行 0.0 s"也是对的**。`rx_mon` 从文件回放，瞬间读完，不到 1 秒的统计周期，
  所以不打 `[STAT]` 行。实时速率看 `tx_test` 侧的 `[STAT]`：图像 14 帧/秒、
  心跳每 5 秒累计 25 帧，`status` 会从首帧的 `0x05` 变成 `0x0D`（bit3 目标位被图像帧点亮）。

再验证航迹帧的"变一次发 3 帧、内容不变不重发"：

```bash
# 准备一份与示例不同的航迹，程序启动时会先发一轮
printf '{"speed":1.0,"waypoints":[[1,2,3],[4,5,6],[7,8,9],[10,11,12],[13,14,15]]}' > /tmp/wp.json

./tx_test -p - -d 8 -j /tmp/wp.json > /tmp/s2.bin 2>/dev/null &
sleep 1
cp ./test_waypoints.json /tmp/wp.json      # ① 内容变化 -> 再发 3 帧
sleep 1
cp ./test_waypoints.json /tmp/wp.json      # ② 只改 mtime，内容没变 -> 不发
sleep 1
printf '{"speed":3.0,"waypoints":[[1,1,1],[2,2,2],[3,3,3],[4,4,4],[5,5,5]]}' > /tmp/wp.json  # ③ 再变 -> 3 帧
wait

./rx_mon -p - < /tmp/s2.bin | grep -cF '[WP'
```

期望输出 **9**，即三次内容变化各 3 帧：

| 时刻 | 动作 | 是否发 | 累计 |
|---|---|---|---|
| t=0 | 启动读到初始 `wp.json` | 发 3 帧 | 3 |
| t=1s | ① 换成 `test_waypoints.json` | 发 3 帧 | 6 |
| t=2s | ② 再 cp 同样的内容（只改 mtime） | **不发** | 6 |
| t=3s | ③ 写 speed=3.0 的新航迹 | 发 3 帧 | 9 |

②那一步是核心：文件签名（mtime/size）变了，但 payload 哈希没变，所以按内容去重不发。
如果结果是 12，说明去重失效，飞控会收到多余的重复航迹帧。

> `grep` 用 `-F` 固定字符串匹配，别写成 `'^\[WP \]'`。
> 后者在某些终端里 `\[` 会被展开成 `$$`（shell 展开成 PID），模式变成 `^12345WP 12345`，
> 结果恒为 0——看着像程序没发航迹，其实是 grep 写错了。

再确认一下连发的 3 帧内容完全一致（只差时间戳）：

```bash
./rx_mon -p - < /tmp/s2.bin | grep -A6F '[WP' | head -20
```

### 第 3 步：真实串口

先确认中转端和检测器都停掉（`/dev/ttyS9` 不能被占用）：

```bash
sudo fuser -v /dev/ttyS9     # 应无输出
```

然后：

```bash
./tx_test -p /dev/ttyS9 -b 460800
```

串口助手切 **HEX 显示**，应看到连续的 `A5 DA 4A 00` 开头、74 字节一组的块。
默认 `motion` 场景下目标做正弦运动，`valid` 恒为 1。

几个专项场景：

```bash
# 验证无目标：valid 恒 0，但帧不停
./tx_test -p /dev/ttyS9 --scenario none

# 验证极性：目标固定画面右侧，x_c 应为正
./tx_test -p /dev/ttyS9 --scenario static-right

# 验证极性：目标固定画面下方，y_c 应为正（新协议 y 向下为正）
./tx_test -p /dev/ttyS9 --scenario static-down

# 验证"链路通、视觉瞎"：3 秒后停发图像帧，心跳继续
./tx_test -p /dev/ttyS9 -b 460800 -j ./test_waypoints.json --video-drop 3 -d 6
```

`--video-drop` 那一项要重点看。**断流时清的是 bit2 和 bit3 两位**，不只是 bit2——
视频断了就不可能有目标，所以"视频有效"和"有目标"必须同时掉：

| 断流前 status | 断流后 | 清掉的位 |
|---|---|---|
| `0x0F`（带 `-j`，四位全亮） | **`0x03`** | bit2 视频有效 + bit3 有目标 |
| `0x0D`（不带 `-j`，没装订航迹） | **`0x01`** | 同上 |

即固定是 `status & 0xF3`。飞控看到 bit2 变 0 应转悬停/搜索，
而不是按最后一次目标继续飞。

`--video-drop` 不带 `-d` 的话程序会一直发到 Ctrl-C，不会自己停——
想自动停就配 `-d`，且 `-d` 的值要比 `--video-drop` 大几秒。

### 第 3.5 步：对接仿真机 / 飞控解析端（三种帧全发）

单独测串口时最常遇到的问题是：**航迹帧只在启动瞬间连发 3 帧（约 5 ms），
之后内容不变就再也不发**。仿真机启动早一点或晚一点都会整段错过，
然后误判"板子没发航迹"。

联调时用 `--wp-repeat` 让航迹周期性无条件重发：

```bash
./tx_test -p /dev/ttyS9 -b 460800 \
          -j ./test_waypoints.json \
          --wp-repeat 2
```

这样三类帧会同时出现在链路上：

| 帧 | 类型码 | 频率 | 触发条件 |
|---|---|---|---|
| 心跳 | `0x01` | 5 Hz（200 ms） | 独立线程，恒定 |
| 航迹 | `0x02` | 每 2 秒一轮，每轮连发 3 帧 | `--wp-repeat 2` |
| 图像 | `0x03` | 13.8 Hz（约 72 ms） | 主循环，恒定 |

`--wp-repeat` 跳过的是**两层去重**（文件签名 + 内容哈希），
航迹内容和 speed 都不会变，只是把同一组航迹按周期重发。
飞控/仿真机收到重复航迹只要按"整帧覆盖"处理即可，协议本身允许重发。

不加 `--wp-repeat` 时的原始语义（只发一次）仍然是默认行为，不受影响。

想先只验心跳和图像、让链路干净些，就加 `--no-waypoint`：

```bash
./tx_test -p /dev/ttyS9 -b 460800 --no-waypoint
```

## 双向验证（可选，需要 socat）

若板子上有 `socat`，可以造一对虚拟串口做全双工测试：

```bash
socat -d -d pty,raw,echo=0,link=/tmp/ttyVA pty,raw,echo=0,link=/tmp/ttyVB &

./tx_test -p /tmp/ttyVA -d 10 &
./rx_mon  -p /tmp/ttyVB
```

没有 `socat` 也不影响，第 2 步的管道法能覆盖除"串口硬件时序"之外的全部逻辑。

## 上真机前必须确认的三件事

1. **波特率 460800 不是 115200**。旧代码是 115200，新协议要 460800。
   杜邦线要短、要共地，4 倍速率对线材和接触更敏感。
2. **TX/RX 交叉**，飞控 RX 接板子 TX。
3. **`/dev/ttyS9` 不能被别的进程占着**（检测器、串口助手都会抢）。

## 常见问题

| 现象 | 原因 | 处理 |
|---|---|---|
| `tx_test` 打开串口失败 `Permission denied` | 用户不在 `dialout` 组 | `sudo usermod -aG dialout $USER` 后重新登录 |
| 串口助手全是乱码 | 用了文本模式 | 切 HEX 显示 |
| 助手看到 `A5 DA` 但帧长不对 | 波特率没改成 460800 | 检查 `-b` 参数和助手设置 |
| `rx_mon` 报大量坏帧 | 波特率不匹配 / 线太长丢字节 | 降到 115200 对比，若坏帧消失就是物理层问题 |
| 心跳正常但 `status.bit2` 一直是 0 | 正常，本测试程序没有真实视频源 | 该位由 `--video-drop` 模拟，实机由检测器填 |
| `grep -c` 数航迹帧返回 0 | 模式里的 `\[` 被 shell 展开成 `$$`→PID | 改用 `grep -cF '[WP'`，不要用正则转义 |
| 日志被 `[WP] 暂时读不到` 刷屏 | 默认 `waypoints.json` 不存在，200 ms 轮询一次 | 已改为每 5 秒最多一条；或加 `-j` 指向真实文件 |
| `--once` 帧 3 与 `ref_frames.py` 对不上 | 两边 `--scenario` 不同 | 加同一个 `--scenario`，或直接 `make test` |

## 移植进 rknn_yolo_project 的步骤

测试通过后：

1. 把 `com_proto.c/h`、`json_lite.c/h` 拷到 `rknn_yolo_project/src/`（或 `include/`）
2. `CMakeLists.txt` 的源文件列表加上这四个文件
3. 把 `yolo_main.cpp` 里的 `writeSerialBinary()` / `writeSerialDetection()` 替换为
   `com_pack_image()` + 一个统一的 `serial_send_frame()`
4. 新增心跳线程（`yolo_main.cpp` 里现在没有），200 ms 发一帧 `com_pack_heartbeat()`
5. 新增航迹监听（轮询 JSON → 哈希比对 → 连发 3 帧）
6. **注意 y 轴符号**：旧代码 `coord_y = h/2 - cy` 是向上为正，
   新协议要传 `cy - h/2`（向下为正）。照搬旧式会让纵向控制变成正反馈。

移植时 `tx_test.c` 里的 `heartbeat_thread()`、`poll_waypoints()`、
`make_box()` 三块可以直接参考，逻辑是现成的。
