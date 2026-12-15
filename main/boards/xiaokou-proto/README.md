# XiaoKou Prototype

`xiaokou-proto` 是小叩 M2-B 触屏 Wi-Fi 语音板型，适配 ESP32-S3 N16R8（16 MB Flash、8 MB Octal PSRAM）。使用原生 `USB` 口供电、烧录和查看日志。

| 模块 | 接线 |
| --- | --- |
| ST7789P3 | 240×280，Y 偏移 20。DC/CS/MOSI/SCLK/RESET 依次为 GPIO9/10/11/12/13。GPIO21 经 S8050 驱动背光，LEDK 禁止直连 GPIO。常亮接法见主仓库接线指南 S08。 |
| CST816T | I²C 0x15，SDA/SCL 共享 GPIO17/18，INT 接 GPIO38，复用 GPIO13 复位。 |
| 双 INMP441 | 3.3 V，两个麦克风共享 `WS=GPIO4`、`SCK=GPIO5`、`SD=GPIO6`。左麦 `L/R` 接 GND，右麦 `L/R` 接 3.3 V。 |
| MAX98357A | 外部 5 V，`DIN=GPIO7`、`BCLK=GPIO15`、`LRC=GPIO16`。喇叭连接功放的两个输出端。 |
| 双臂 MG90S（M3-A） | 外部 5 V 电源轨（与开发板共地）：左臂信号 `GPIO47`、右臂信号 `GPIO46`；舵机红线接 `5V`、棕/黑线接 `GND`，信号线（橙/黄）接对应 GPIO。`GPIO46` 是 strapping 引脚，上电瞬间勿强驱动。 |
| 对话和配网 | 板载 `BOOT`（`GPIO0`，按下为低）。 |
| 麦克风静音 | `GPIO3` 到 GND 的常开轻触按键。上电及复位时松开。 |

外部 5 V 电源与开发板共地，开发板 `5Vin` 悬空。固件以 16 kHz 读取双声道麦克风，平均为单声道 PCM 后进入小智语音链路。云端音频在设备上重采样，MAX98357A 使用 48 kHz 的 `LRC` 时钟。默认音量为 30%。 [MAX98357A 数据手册](https://www.analog.com/media/en/technical-documentation/data-sheets/MAX98357A-MAX98357B.pdf#page=19)

## 构建与烧录

从 `xiaozhi-esp32` 根目录，在已激活的 ESP-IDF 6.1 环境中运行。示例中的 `COM6` 使用实际识别的原生 USB 串口替换。

```powershell
python scripts/build.py xiaokou-proto --name xiaokou-proto --language zh-CN --wake-word disabled
idf.py -p COM6 flash monitor
```

合并镜像为 `build/merged-binary.bin`，烧录起始地址为 Flash `0x0`。自动下载失败时，按住 `BOOT`、轻按并松开 `RST`、松开 `BOOT`，然后检查下载模式下的 COM 号。烧录校验通过后若设备停在下载模式，松开 `BOOT` 并轻按 `RST` 启动固件。

## M2-B 屏幕联调

- 启动时检查 `XkScreen: CST816 ID` 和 `240x280 flushed eyes`。用 `face happy`、`face neutral` 切换表情。触屏拖动控制视线并显示黄色指环，松开后恢复雷达跟随。聆听、说话期间临时覆盖表情，眼高和亮度由输出 PCM 峰值驱动。
- 两次执行 `face dump` 比较 `frames` 和 `touch_samples`。传输计数只能确认 SPI 已发送。肉眼核对居中、颜色、眨眼和滑动残影。
- `face qr` 预览测试热点 `XiaoKou-Test` 的二维码 10 秒，不启动热点。正式配网显示当前开放热点的 Wi-Fi 二维码，扫码加入后按手机弹窗或串口提示打开配置页。
- `face still` 暂停待机画面 30 秒，`face live` 恢复。用 `face full` 将 GPIO21 置为恒高，`face pwm` 切到 75% PWM。这两项诊断不写入 NVS。常亮接地接法不支持调光。
- 屏幕任务从长度为 1 的队列取最新表情帧，在 120×140 画布上光栅化，放大两倍后分条发送 RGB565。背光用 LEDC timer 2 / channel 3，SPI 中断分配到 CPU 1。

## 联调

1. 首次开机自动进入热点配网。运行中长按 `BOOT` 约两秒可重新配网。串口的 `Display` 日志会显示实际热点名和本地配网页地址。
2. 在配网页选择 2.4 GHz Wi-Fi。设备联网后，串口和喇叭会提示绑定码。在小智控制台用此码添加设备。见[小智配网与绑定文档](https://docs.xiaozhi.me/zh/getting-started/wifi-and-binding.html)。
3. 等待设备进入 `idle`，短按 `BOOT` 开始录音，在 `listening` 状态询问“今天天气怎么样”，说完再短按一次结束录音。串口显示识别文字和回复文字，喇叭播报中文回答。
4. 收音时串口报告 `INMP441 peak L=… R=…`。靠近左右两麦分别说话，检查相应声道电平上升。按一次外接静音键切换到 `Microphone muted`，收音帧置零。再按一次恢复收音。

配网期间可短按 `BOOT` 录音，再短按一次回放，用来单独检查本地音频链路。

提示音无声时，先量功放端 `VIN`、`SD` 对 `GND` 的电压。`SD` 接近 0 V 时功放关断。断开 USB 和外部 5 V 后，测两块板的 `GND` 之间是否导通，再从 ESP32 的排针焊点逐根测到功放的 `DIN`、`BCLK`、`LRC` 焊点。检查喇叭的两根线是否分别压紧在 `+`、`−` 端子中。 [MAX98357A 数据手册](https://www.analog.com/media/en/technical-documentation/data-sheets/MAX98357A-MAX98357B.pdf#page=17)

## M3-A：双臂 MG90S 与 `servo` 调试命令

固件在启动时初始化 `GPIO47/46` 的 LEDC 50Hz PWM（脉宽 500–2500µs ↔ 0–180°，软限位
默认 `[20°,160°]`），并在原生 USB 串口（115200）上启动 esp_console REPL，提示符 `xiaokou> `。
直接输入命令即可调试（串口终端或脚本均可）：

```text
servo                          # 双臂状态（相位/角度/软限位/断波状态）
servo move left 120 600        # 左臂 120°，600ms Minimum-Jerk 缓动（省略 ms 自动算时长）
servo move right 45
servo limits left 30 150       # 收紧软限位
servo detach all               # 立即断波卸力（可手掰）
servo attach all               # 重新上力并保持当前角度
servo probe left 250           # 用 GPIO 边沿回读测量 50Hz 周期与高电平脉宽
servo selftest                 # 无人值守 HIL 自检：50Hz/脉宽映射/缓动/限位/400ms 断波/重新上力
```

到达目标后保持 400ms 自动断波（PWM 输出恒低、舵机无保持扭矩），`servo status` 中相位变为
`detached`；再次 `move`/`attach` 会自动恢复输出。`servo selftest` 的每项输出 `[PASS]/[FAIL]`，
最后一行 `[servo-selftest] RESULT=PASS checks=N/N` 可直接被自动化脚本断言。

## M4-A 感知与氛围外设

外设与开发板共地。APDS-9960 和 AHT20 接 3.3 V，共用 `SDA=GPIO17`、`SCL=GPIO18`。
APDS-9960 的 `INT` 悬空。`PS` 焊桥开路的模块需把红外发射灯电源脚 `VL` 接到同一条 3.3 V 电源轨，
`PS` 闭合时 `VL` 可悬空。LD2450 接外部 5 V，雷达 `TX` 接 `GPIO41`，
使用 UART2、256000 bps、8N1。头顶、后背、下巴铜箔依次接 `GPIO1/2/14`。
灯条 `IN` 接 `GPIO48`，带驱动管的振动模块 `IN` 接 `GPIO8`。

| 串口命令 | 输出或动作 |
| --- | --- |
| `radar dump` | 最近一帧的三个原始目标槽、串口字节数、帧龄、选人角度、眼睛横向位置。 |
| `radar probe` | 采集 GPIO41 的串口边沿并估算实际波特率。出现零边沿时，额外检查输入是否随弱下拉变化。 |
| `i2c scan` | 异步扫描总线，约 2.3 s 后打印设备数。APDS-9960 为 `0x39`，AHT20 为 `0x38`。 |
| `sensors dump` | APDS 接近量、RGBC、照度估算、最近手势，AHT20 温湿度与 CRC 计数，以及三路触摸状态。 |
| `touch dump`、`touch calibrate` | 读取或重建触摸基线。校准时松开三片铜箔，等待三路均显示 `ready=1`。 |
| `led test red`、`led test green`、`led test blue`、`led test white` | 点亮八颗灯 2 s，单色通道最高 `76/255`。用 `led off` 提前熄灭。 |
| `vibe test` | 在 `GPIO8` 输出约 250 ms 的 1 kHz PWM。用 `vibe off` 提前停止。 |

开机时让 APDS-9960 正前方保持无遮挡，固件会用接近与手势背景值设置阈值。串口的
`enter` 和 `exit` 分别显示接近进入阈值和手势退出阈值。

雷达在前方 0.3–3 m 内优先选最近目标，靠坐标持续跟随。候选持续 400 ms 比当前目标近至少
0.3 m 时切换。短时丢失保留视线 350 ms，随后矢量眼睛回中。也可从
`gaze_x` 和 `eye_cx` 读取眼睛引擎的输出。

## M3-B 头部 SCS0009 总线与 MCP 动作工具

头部两轴为飞特 `SCS0009` 总线舵机，经 `FE-URT-2` 转接板接 UART1：`TX=GPIO42`、
`RX=GPIO40`、1 Mbps 8N1（官方手册直连 `GPIO42→TXD`、`GPIO40→RXD`；转接板电平拨 `3V3`，
DC 5V 直供底部 `TTL-Bus`，Type-C 悬空）。`pan=ID1`、`tilt=ID2`，出厂单颗改 ID 前先写
`0x30=0` 解锁 EPROM。协议与内存表见 `docs/飞特总线舵机资料/`。

| 串口命令 | 输出或动作 |
| --- | --- |
| `servo head` / `servo head status` | 总线状态、两轴位置/目标/负载、保护与动作状态、NVS 标定。 |
| `servo head scan [first] [last]` | 逐 ID PING 扫描（默认 0..12），期望 `found=2 ids=1,2`。 |
| `servo head move <pan\|tilt> <deg> [ms]` | 单轴定位（软限位 `pan 80..220`、`tilt 105..195`，中位 150）。 |
| `servo head pose <pan> <tilt> [ms]` | `SYNC WRITE` 双轴同动。 |
| `servo head read [pan\|tilt\|all]` | 总线回读位置/负载/电压/温度。 |
| `servo head torque on\|off\|damp` | 扭矩开关（`0x28`）。 |
| `servo head cal show\|reset\|<pan\|tilt> <offset> [rev\|norev]` | NVS 零点/方向标定（立即写盘）。 |
| `servo head guard on\|off\|status` | 被掰头卸力保护开关与统计。 |
| `servo head simgrab <load>` | 注入模拟负载，验证“卸力 + 生气表情 + 松手恢复”链路。 |
| `servo head bus` | 接线排障：GPIO 电平、总线统计、1M/500k × 直连/交换矩阵。 |
| `servo head selftest` | HIL 自检：扫描/定位误差 ≤5°/重复定位/扭矩/遥测/标定/保护/动作。 |
| `servo action nod\|shake\|wave\|stretch\|home\|stop\|status` | 动作原语（头+双臂+表情联动）。 |
| `servo face <id>` | 切换矢量表情（`neutral/happy/sad/angry/.../confused`）。 |
| `mcp list`、`mcp call <tool> [json]` | 本地 MCP 诊断：走与云端相同的 `McpServer::ParseMessage` 分发。 |

设备端注册 10 个 `self.robot.*` MCP 工具：`look / nod / shake_head / wave / stretch / home /
set_emotion / sleep / wake / get_status`（M5 新增 `sleep / wake`）。回调在应用主任务执行，均为非阻塞：定位为单次总线事务，动作入队
由 20 Hz 头部任务执行，表情通过原子请求交给外围任务修改 `FaceEngine`（无屏时串口可见
`XiaokouPeripherals: face expression=...` 日志）。

实机状态（2026-12-12）：双舵机菊花链（`pan=ID1 / tilt=ID2`）已联调通过——`scan found=2`、
双轴定位误差 ≤0.4°、`servo head selftest` 10/10、`tools/hil/scs_head_hil_test.py` **36/36**。
剩余“头部装配后真实手掰”与“联网后云端语音”两项现场验收，详见 `docs/12-M3验收记录.md` 阶段 B §6.3。

## M4-B 敲桌唤醒与感知融合

BMI270 接 3.3 V，与 APDS-9960 和 AHT20 共用 `GPIO17/18`。将 BMI270 的 `INT1` 接到 `GPIO39`，平放并固定在底座。启动时加载 Bosch Legacy 配置，`imu dump` 显示 `online=1 id=0x24 init=0x01` 后可用 `imu irq` 实测中断线。`INT1` 接收 FIFO 水位中断，固件读取 200 Hz 加速度数据，识别短暂的竖直振动并在搬动期间抑制唤醒。敲桌会睁眼、亮灯，并在待命时开启聆听。

| 串口命令 | 用途 |
| --- | --- |
| `imu dump` | 六轴读数、姿态、GPIO39 和 Bosch 特性中断、FIFO 采样、搬动与侧碰抑制计数 |
| `imu irq` | 临时映射数据就绪中断以验证实体接线 |
| `imu sensitivity 0..15` | 调整当前敲击阈值，缺省 3（FIFO 门限 0.075 g） |
| `imu wake on\|off` | 切换敲桌进入语音聆听 |
| `radar dump`、`radar track on\|off` | 查看眼头跟随数据和切换自主头部跟随 |
| `audio doa` | 双麦方向、时延、置信度和帧数 |
| `audio stop` | 结束聆听并回到待命 |
| `imu inject knock\|picked_up\|shaken\|fallen` | 注入本地反射 |

眼睛目标领先舵机约 200 ms。头部手动动作、扭矩与保护优先。有效的雷达目标优先于声音粗定位。台架验收记录在主仓库的 `docs/13-M4验收记录.md` 阶段 B。

## M2-A 音频链路诊断

| 串口命令 | 输出或动作 |
| --- | --- |
| `audio status` | 打印编解码器采样率（麦 16 kHz / 扬声器 48 kHz）、通道数、音量、输入输出使能与设备状态。 |
| `audio play [success\|popup\|welcome\|exclamation\|wificonfig]` | 走 `AudioService::PlaySound` 的本地提示音播放链路（解码→重采样→I²S→功放），默认 `success`。 |
| `audio mic [ms]` | 用 `AudioService::ReadAudioData` 采集麦克风，打印帧数、直流均值、RMS、峰值与 50/100/500/623/831/1k/2k/4k Hz 的 Goertzel 幅值。 |
| `audio tone [Hz] [ms] [volume]` | 默认 32-bit 单声道双槽配置，直接向 I²S 写单音正弦（默认 1000 Hz / 1000 ms / 音量 50），用于人耳确认外放或万用表测功放输出。 |
| `audio tone16 [Hz] [ms] [volume]` | 把 TX 临时改为 **16-bit 立体声 48 kHz**（`BCLK=32×fs`，MAX98357A 最常见兼容配置）写单音，用于排除“32-bit 帧格式未被功放识别”这一类软件疑点，结束后自动恢复默认配置。 |
| `audio selftest [Hz] [volume]` | 先采静音基线，再依次播放 `success` 提示音与 1.5 s 单音，同时用双 INMP441 采声做去直流 RMS + Goertzel 频率选择性判定，最后输出 `[audio] selftest RESULT=PASS/FAIL`。 |

`audio selftest` 用麦克风回声判断功放与喇叭是否真的发声，因此不需要人耳即可在台架上
自动验证 I²S → MAX98357A → 喇叭 → 麦克风 的整条外放链路。`tools/hil/audio_hil_test.py`
会依次调用 `audio status`、`audio mic` 与 `audio selftest` 并断言结果（测试期间若外放
正常，会听到约 1.5 秒的 1 kHz 提示音）。直接操作 codec 前后会等待 `AudioService` 的
电源计时器自行停止，避免它在采样中途关闭麦克风或功放。

另外，短按 `BOOT` 结束录音后，回复的第一帧 PCM 写入 I²S 时会打印
`XiaokouProto: reply audio latency=... ms (listen stop -> first PCM write)`，
可直接作为 M2 验收“首包语音到达响应”的测量值。

## M5 宠物大脑与离线存活

`xiaokou_brain.cc` 在 Core 1 上运行 20 Hz `xk_brain` 任务与 Core 0 `xk_sfx` 本地提示音任务，将触控、雷达、手势/光照、头部保护、`DeviceState` 语音状态与云端 `SetEmotion` 统一经 `xk::EventBus` 接入 `PetBrain`：

- **5 维情绪与持久化**：NVS 命名空间 `xk_brain` 节流持久化长期亲密度 `affection`，其余情绪随时间自然回落；暗光环境加速困倦。
- **聆听安静模式**：进入 `Listening` / `Connecting` 时挂起头部与双臂舵机（立即断波 MG90S PWM `out=off`）并静默振动马达，消除近场麦克风噪声干扰。
- **断网离线存活 + 困惑“咿呀声”**：断网状态下保持本地呼吸、眨眼、雷达眼领头 200ms 追踪及触摸/敲桌反应；此时短按 `BOOT` 触发 `WakeWordEvent` 进入 `OfflineConfused`（困惑表情 + `?` 图标 + 琥珀色交替灯效 `max<=76` + 470 ms 本地合成双音节“咿呀声”），2.6 s 后自动回 `Idle`。

| 串口命令 / MCP | 用途 |
| --- | --- |
| `mood dump \| set <dim> <val> \| save \| reset` | 读取、临时修改或持久化/重置 5 维情绪状态 |
| `event <knock\|touch\|person\|gesture\|imu\|grab\|release\|voice\|wake\|net\|sleep\|wake_cmd> ...` | 向 `xk::EventBus` 注入合成事件验证联动 |
| `brain status \| sleep \| wake \| quiet <on\|off> \| net <online\|offline> \| pause [ms] \| resume \| sfx <id> [vol] [delay_ms] \| selftest` | 查询完整大脑状态、切换模式、暂停/恢复、延时及指定音量试播合成音效或运行 8 项自检 |
| `self.robot.sleep` / `self.robot.wake` / `self.robot.get_status` | M5 新增睡眠/唤醒工具，`get_status` 同步返回情绪与传感器摘要（工具总数 10 个） |

实机验收（2026-12-14）：烧录后在仓库根目录运行 `python tools/hil/brain_hil_test.py --port COM6 --reboot-check` 已通过 **22/22** 全项断言（含 LCD、`brain selftest 8/8`、Listening 安静模式双臂 `out=off`、离线“咿呀声”喇叭声学回环与 NVS 重启持久化；详见主仓库 `docs/14-M5验收记录.md`）。
