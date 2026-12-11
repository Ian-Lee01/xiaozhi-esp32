# XiaoKou Prototype

`xiaokou-proto` 是小叩 M2-A 的无屏 Wi-Fi 语音板型，适配 ESP32-S3 N16R8（16 MB Flash、8 MB Octal PSRAM）。使用原生 `USB` 口供电、烧录和查看日志。

| 模块 | 接线 |
| --- | --- |
| 双 INMP441 | 3.3 V，两个麦克风共享 `WS=GPIO4`、`SCK=GPIO5`、`SD=GPIO6`。左麦 `L/R` 接 GND，右麦 `L/R` 接 3.3 V。 |
| MAX98357A | 外部 5 V，`DIN=GPIO7`、`BCLK=GPIO15`、`LRC=GPIO16`。喇叭连接功放的两个输出端。 |
| 双臂 MG90S（M3-A） | 外部 5 V 电源轨（与开发板共地）：左臂信号 `GPIO47`、右臂信号 `GPIO46`；舵机红线接 `5V`、棕/黑线接 `GND`，信号线（橙/黄）接对应 GPIO。`GPIO46` 是 strapping 引脚，上电瞬间勿强驱动。 |
| 对话和配网 | 板载 `BOOT`（`GPIO0`，按下为低）。 |
| 麦克风静音 | `GPIO3` 到 GND 的常开轻触按键。上电及复位时松开。 |

外部 5 V 电源与开发板共地，开发板 `5Vin` 悬空。固件以 16 kHz 读取双声道麦克风，平均为单声道 PCM 后进入小智语音链路。功放输出为 24 kHz，首次启动音量为 30%。

## 构建与烧录

从 `xiaozhi-esp32` 根目录，在已激活的 ESP-IDF 6.1 环境中运行。示例中的 `COM6` 使用实际识别的原生 USB 串口替换。

```powershell
python scripts/build.py xiaokou-proto --name xiaokou-proto --language zh-CN --wake-word disabled
idf.py -p COM6 flash monitor
```

合并镜像为 `build/merged-binary.bin`，烧录起始地址为 Flash `0x0`。自动下载失败时，按住 `BOOT`、轻按并松开 `RST`、松开 `BOOT`，然后检查下载模式下的 COM 号。烧录校验通过后若设备停在下载模式，松开 `BOOT` 并轻按 `RST` 启动固件。

## 联调

1. 首次开机自动进入热点配网。运行中长按 `BOOT` 约两秒可重新配网。串口的 `Display` 日志会显示实际热点名和本地配网页地址。
2. 在配网页选择 2.4 GHz Wi-Fi。设备联网后，串口和喇叭会提示绑定码。在小智控制台用此码添加设备。见[小智配网与绑定文档](https://docs.xiaozhi.me/zh/getting-started/wifi-and-binding.html)。
3. 等待设备进入 `idle`，短按 `BOOT`，在 `listening` 状态询问“今天天气怎么样”。串口显示识别文字和回复文字，喇叭播报中文回答。
4. 收音时串口报告 `INMP441 peak L=… R=…`。靠近左右两麦分别说话，检查相应声道电平上升。按一次外接静音键切换到 `Microphone muted`，收音帧置零。再按一次恢复收音。

配网期间可短按 `BOOT` 录音，再短按一次回放，用来单独检查本地音频链路。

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
