#pragma once

#include <cstddef>

#include "xiaokou_core/effects/sfx_synth.h"
#include "xiaokou_core/events/event_bus.h"

/** @brief 获取设备全局事件总线（线程安全）。 */
xk::EventBus& XiaokouEventBus();

/** @brief 启动 M5 宠物大脑任务（20Hz，Core 1）并注册 `mood` / `event` / `brain` 串口命令。 */
void StartXiaokouBrain();

bool XiaokouBrainIsStarted();
bool XiaokouBrainIsQuietMode();
bool XiaokouBrainIsNetworkOnline();
bool XiaokouBrainIsSleeping();
bool XiaokouBrainAllowAttentionTracking();

/** @brief 获取当前宠物大脑状态摘要文本（供 `self.robot.get_status` 附加）。 */
void XiaokouBrainGetSummary(char* out, size_t capacity);

/** @brief 宠物大脑的结构化遥测快照（M7 小叩总线 state 上报用）。 */
struct XiaokouBrainTelemetry {
    float mood_score{0.0f};
    float valence{0.0f};
    float arousal{0.0f};
    float energy{0.0f};
    float boredom{0.0f};
    float affection{0.0f};
    bool quiet{false};
    bool online{false};
    bool sleeping{false};
    bool started{false};
};

/** @brief 线程安全地读取当前情绪/在线遥测；大脑尚未启动时返回 false。 */
bool XiaokouBrainGetTelemetry(XiaokouBrainTelemetry& out);

/** @brief 在音频空闲时播放本地合成音效（如断网困惑“咿呀声”），非阻塞入队。 */
void XiaokouQueueSfx(xk::effects::SfxId id, int volume_override = -1);

/** @brief 板级提供的音频播放实现（定义在 xiaokou_proto.cc）。 */
bool XiaokouCodecPlaySfx(xk::effects::SfxId id, int volume_override = -1);
