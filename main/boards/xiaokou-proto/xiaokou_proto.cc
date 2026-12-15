#include "application.h"
#include "button.h"
#include "codecs/no_audio_codec.h"
#include "config.h"
#include "display.h"
#include "led/led.h"
#include "wifi_board.h"
#include "xiaokou_apps.h"
#include "xiaokou_brain.h"
#include "xiaokou_device_bus.h"
#include "xiaokou_peripherals.h"
#include "xiaokou_robot_mcp.h"
#include "xiaokou_screen.h"

#include <driver/i2s_std.h>
#include <esp_log.h>
#include <esp_timer.h>

#include "xiaokou_hal_esp/head_subsystem.h"

#include "xiaokou_core/audio/acoustic_probe.h"
#include "xiaokou_core/effects/sfx_synth.h"
#include "xiaokou_core/events/event_bus.h"
#include "xiaokou_hal_esp/servo_subsystem.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <vector>

namespace {

constexpr char kTag[] = "XiaokouProto";
// A 16-bit shift preserves the native scale. Use 12 dB of digital gain for speech.
constexpr int kMicPcmShift = 14;

// M2 验收的“首包语音到达响应”测量点：BOOT 结束录音时记录时间戳，回复的第一帧 PCM
// 真正写入 I2S（=功放开始出声）时打印差值。该日志可直接作为 docs/06 M2 验收证据。
std::atomic<int64_t> g_listen_stop_us{-1};

class XiaokouProtoAudioCodec : public NoAudioCodecSimplex {
public:
    XiaokouProtoAudioCodec()
        : NoAudioCodecSimplex(kMicSampleRate, kSpeakerSampleRate, kSpeakerBclk, kSpeakerLrc,
                              kSpeakerData, I2S_STD_SLOT_BOTH, kMicSck, kMicWs, kMicData,
                              I2S_STD_SLOT_LEFT) {
        // The two INMP441s share SD and drive opposite WS slots. Keep both 32-bit slots.
        const i2s_std_slot_config_t mic_slots =
            I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_STEREO);
        ESP_ERROR_CHECK(i2s_channel_reconfig_std_slot(rx_handle_, &mic_slots));
        output_volume_ = 30;
    }

    void ToggleMute() { SetMicMuted(!MicMuted()); }

    void SetMicMuted(bool muted) {
        muted_.store(muted);
        if (muted) {
            XiaokouClearDoa();
        }
        ESP_LOGI(kTag, "Microphone %s", muted ? "muted" : "unmuted");
    }

    bool MicMuted() const { return muted_.load(); }

    /** @brief 用户结束录音时打点，等待回复第一帧 PCM 写入 I2S 时打印端到端时延。 */
    void MarkListenStop() { g_listen_stop_us.store(esp_timer_get_time()); }
    bool WantsIdleInput() const override { return true; }

    /**
     * @brief 备用输出格式自检：把 TX 临时改为 16-bit 立体声 48 kHz 并直接写 I2S。
     *
     * MAX98357A 最常见的兼容配置是 16-bit 立体声（BCLK=32×fs）。当默认的 32-bit
     * 单声道双槽配置听不到声音时，用本自检排除“32-bit 帧格式未被功放识别”这一软件疑点。
     * 结束后恢复默认槽/时钟配置，避免影响正常播放。
     */
    esp_err_t PlayTone16Bit(int freq_hz, int duration_ms, int volume) {
        if (freq_hz < 100 || freq_hz > 12000 || duration_ms < 100 || duration_ms > 5000 ||
            volume < 1 || volume > 100) {
            return ESP_ERR_INVALID_ARG;
        }
        if (output_enabled_) {
            EnableOutput(false);
        }

        i2s_std_slot_config_t slot =
            I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO);
        slot.slot_mask = I2S_STD_SLOT_BOTH;
        esp_err_t err = i2s_channel_reconfig_std_slot(tx_handle_, &slot);
        if (err == ESP_OK) {
            const i2s_std_clk_config_t clk = I2S_STD_CLK_DEFAULT_CONFIG(kSpeakerSampleRate);
            err = i2s_channel_reconfig_std_clock(tx_handle_, &clk);
        }
        if (err != ESP_OK) {
            ESP_LOGE(kTag, "tone16 reconfig failed: %s", esp_err_to_name(err));
            return err;
        }
        EnableOutput(true);

        constexpr int kChunkSamples = 480;  // 10 ms @ 48 kHz
        const double volume_factor = std::pow(volume / 100.0, 2.0) * 65536.0;
        xk::audio::SineTone tone(kSpeakerSampleRate, freq_hz, 20000);
        std::vector<int16_t> mono(kChunkSamples);
        std::vector<int16_t> interleaved(kChunkSamples * 2);
        const int frames = std::max(1, duration_ms / 10);
        for (int frame = 0; frame < frames && err == ESP_OK; ++frame) {
            tone.fill(mono.data(), kChunkSamples);
            for (int i = 0; i < kChunkSamples; ++i) {
                const auto value = static_cast<int16_t>(
                    std::clamp(static_cast<int>(std::lround(mono[i] * volume_factor / 65536.0)),
                               -32768, 32767));
                interleaved[2 * i] = value;
                interleaved[2 * i + 1] = value;
            }
            size_t written = 0;
            err = i2s_channel_write(tx_handle_, interleaved.data(),
                                    interleaved.size() * sizeof(int16_t), &written, portMAX_DELAY);
        }
        EnableOutput(false);

        // 恢复文件默认的 32-bit 单声道双槽 48 kHz（正常播放依赖该配置）。
        slot = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_MONO);
        slot.slot_mask = I2S_STD_SLOT_BOTH;
        const i2s_std_clk_config_t restore_clk = I2S_STD_CLK_DEFAULT_CONFIG(kSpeakerSampleRate);
        if (i2s_channel_reconfig_std_slot(tx_handle_, &slot) != ESP_OK ||
            i2s_channel_reconfig_std_clock(tx_handle_, &restore_clk) != ESP_OK) {
            ESP_LOGE(kTag, "tone16 restore config failed");
        }
        return err;
    }

    void EnableOutput(bool enable) override {
        std::lock_guard<std::mutex> ctrl_lock(output_ctrl_mutex_);
        if (!enable && sfx_playing_.load()) {
            return;
        }
        NoAudioCodecSimplex::EnableOutput(enable);
    }

    bool PlaySfx(xk::effects::SfxId id, int volume_override = -1) {
        std::lock_guard<std::mutex> lock(sfx_mutex_);
        xk::effects::SfxSynthesizer synth;
        if (!synth.start(id, kSpeakerSampleRate, 0.80f)) {
            return false;
        }
        auto& audio_service = Application::GetInstance().GetAudioService();
        if (!audio_service.IsPlaybackIdle()) {
            return false;
        }
        bool was_enabled = false;
        const int prev_volume = output_volume_;
        if (volume_override >= 1 && volume_override <= 100) {
            output_volume_ = volume_override;
        }
        {
            std::lock_guard<std::mutex> ctrl_lock(output_ctrl_mutex_);
            was_enabled = output_enabled_;
            sfx_playing_.store(true);
            if (!was_enabled) {
                NoAudioCodecSimplex::EnableOutput(true);
            }
        }
        std::array<int16_t, 480> chunk{};
        while (true) {
            const size_t n = synth.render(chunk.data(), chunk.size());
            if (n == 0) {
                break;
            }
            speaker_us_.store(esp_timer_get_time());
            NoAudioCodecSimplex::Write(chunk.data(), static_cast<int>(n));
        }
        speaker_us_.store(esp_timer_get_time());
        {
            std::lock_guard<std::mutex> ctrl_lock(output_ctrl_mutex_);
            sfx_playing_.store(false);
            if (!was_enabled && output_enabled_ && audio_service.IsPlaybackIdle()) {
                NoAudioCodecSimplex::EnableOutput(false);
            }
        }
        output_volume_ = prev_volume;
        return true;
    }

    bool PlaySpeech(const uint8_t* data, size_t size, bool timer_prompt) {
        std::lock_guard<std::mutex> lock(sfx_mutex_);
        auto& app = Application::GetInstance();
        auto& audio = app.GetAudioService();
        const auto can_play = [&]() {
            return app.GetDeviceState() == kDeviceStateIdle && audio.IsPlaybackIdle() &&
                   !XiaokouAppsDnd() && (timer_prompt || !XiaokouAppsFocusing());
        };
        if (!data || !size || !can_play()) {
            return false;
        }
        bool was_enabled = false;
        {
            std::lock_guard<std::mutex> ctrl_lock(output_ctrl_mutex_);
            was_enabled = output_enabled_;
            sfx_playing_.store(true);
            if (!was_enabled) {
                NoAudioCodecSimplex::EnableOutput(true);
            }
        }
        const auto decode = [](uint8_t sample) {
            const int code = sample ^ 0xff;
            const int magnitude = ((code & 15) * 8 + 132) << ((code >> 4) & 7);
            return (code & 128) ? 132 - magnitude : magnitude - 132;
        };
        constexpr size_t kInputPerBlock = 80;
        constexpr size_t kUpsample = kSpeakerSampleRate / 8000;
        std::array<int16_t, kInputPerBlock * kUpsample> chunk{};
        size_t offset = 0;
        while (offset < size && can_play()) {
            const size_t frames = std::min(size - offset, kInputPerBlock);
            for (size_t i = 0; i < frames; ++i) {
                const int current = decode(data[offset + i]);
                const int next = offset + i + 1 < size ? decode(data[offset + i + 1]) : 0;
                for (size_t step = 0; step < kUpsample; ++step) {
                    chunk[i * kUpsample + step] =
                        static_cast<int16_t>(current + (next - current) * static_cast<int>(step) /
                                                           static_cast<int>(kUpsample));
                }
            }
            const int samples = static_cast<int>(frames * kUpsample);
            speaker_us_.store(esp_timer_get_time());
            XiaokouScreen::Instance().Playback(chunk.data(), samples);
            if (NoAudioCodecSimplex::Write(chunk.data(), samples) != samples) {
                break;
            }
            offset += frames;
        }
        {
            std::lock_guard<std::mutex> ctrl_lock(output_ctrl_mutex_);
            sfx_playing_.store(false);
            if (!was_enabled && output_enabled_ && audio.IsPlaybackIdle()) {
                NoAudioCodecSimplex::EnableOutput(false);
            }
        }
        return offset == size;
    }

private:
    std::array<std::array<int32_t, 2>, AUDIO_CODEC_DMA_FRAME_NUM> stereo_buffer_{};
    std::atomic<bool> muted_{false};
    std::atomic<bool> sfx_playing_{false};
    std::mutex sfx_mutex_{};
    std::mutex output_ctrl_mutex_{};
    int64_t last_tts_rms_us_{0};
    int peak_left_ = 0;
    int peak_right_ = 0;
    int measured_samples_ = 0;
    XiaokouStereoFrame doa_frame_{};
    size_t doa_frames_ = 0;
    int64_t last_doa_us_ = 0;
    std::atomic<int64_t> speaker_us_{0};

    int Write(const int16_t* data, int samples) override {
        speaker_us_.store(esp_timer_get_time());
        const int64_t stop_us = g_listen_stop_us.exchange(-1);
        const int64_t now_us = esp_timer_get_time();
        if (stop_us >= 0) {
            ESP_LOGI(kTag, "reply audio latency=%.1f ms (listen stop -> first PCM write)",
                     static_cast<double>(now_us - stop_us) / 1000.0);
        }
        XiaokouScreen::Instance().Playback(data, samples);
        if (!sfx_playing_.load() && data != nullptr && samples > 0 &&
            (now_us - last_tts_rms_us_) >= 50'000) {
            last_tts_rms_us_ = now_us;
            double sum_sq = 0.0;
            const int step = std::max(1, samples / 64);
            int count = 0;
            for (int i = 0; i < samples; i += step) {
                const double s = static_cast<double>(data[i]) / 32768.0;
                sum_sq += s * s;
                ++count;
            }
            const float rms =
                count > 0
                    ? std::clamp(static_cast<float>(std::sqrt(sum_sq / count) * 3.2), 0.0f, 1.0f)
                    : 0.0f;
            XiaokouEventBus().publish(
                xk::Event::tts_audio_level(rms, static_cast<uint32_t>(now_us / 1000)));
        }
        if (samples > 0) {
            XiaokouAppsPcm(data, static_cast<size_t>(samples), true);
        }
        return NoAudioCodecSimplex::Write(data, samples);
    }

    int Read(int16_t* dest, int samples) override {
        constexpr uint32_t kReadTimeoutMs = 200;
        const auto state = Application::GetInstance().GetDeviceState();
        const int64_t now = esp_timer_get_time();
        const bool muted = muted_.load();
        const bool doa_allowed = !muted && now - speaker_us_.load() > 300'000 &&
                                 (state == kDeviceStateIdle || state == kDeviceStateListening);
        if (!doa_allowed) {
            if (last_doa_us_ != 0) {
                XiaokouClearDoa();
            }
            doa_frames_ = 0;
            last_doa_us_ = 0;
        }
        for (int offset = 0; offset < samples;) {
            const int frames = std::min(samples - offset, AUDIO_CODEC_DMA_FRAME_NUM);
            const size_t requested = frames * sizeof(stereo_buffer_[0]);
            size_t received = 0;
            if (i2s_channel_read(rx_handle_, stereo_buffer_.data(), requested, &received,
                                 kReadTimeoutMs) != ESP_OK ||
                received != requested) {
                return 0;
            }

            if (muted) {
                std::fill_n(dest + offset, frames, 0);
                peak_left_ = peak_right_ = measured_samples_ = 0;
            } else {
                for (int i = 0; i < frames; ++i) {
                    const int left = stereo_buffer_[i][0] >> kMicPcmShift;
                    const int right = stereo_buffer_[i][1] >> kMicPcmShift;
                    peak_left_ = std::max(peak_left_, std::abs(left));
                    peak_right_ = std::max(peak_right_, std::abs(right));
                    if (doa_allowed && now - last_doa_us_ >= 64'000) {
                        CaptureStereo(left, right, now);
                    }
                    // The uplink takes mono PCM. Average in 32 bits before clipping to PCM16.
                    dest[offset + i] = static_cast<int16_t>(
                        std::clamp((left + right) / 2, int{INT16_MIN}, int{INT16_MAX}));
                }
                measured_samples_ += frames;
                if (measured_samples_ >= kMicSampleRate) {
                    if (state != kDeviceStateIdle) {
                        ESP_LOGI(kTag, "INMP441 peak L=%d R=%d (PCM16)",
                                 std::min(peak_left_, int{INT16_MAX}),
                                 std::min(peak_right_, int{INT16_MAX}));
                    }
                    peak_left_ = peak_right_ = measured_samples_ = 0;
                }
            }
            offset += frames;
        }
        if (samples > 0 && !MicMuted()) {
            XiaokouAppsPcm(dest, static_cast<size_t>(samples), false);
        }
        return samples;
    }

    void CaptureStereo(int left, int right, int64_t now) {
        doa_frame_.left[doa_frames_] =
            static_cast<int16_t>(std::clamp(left, int{INT16_MIN}, int{INT16_MAX}));
        doa_frame_.right[doa_frames_] =
            static_cast<int16_t>(std::clamp(right, int{INT16_MIN}, int{INT16_MAX}));
        if (++doa_frames_ == doa_frame_.left.size()) {
            doa_frame_.captured_us = now;
            XiaokouSubmitStereo(doa_frame_);
            last_doa_us_ = now;
            doa_frames_ = 0;
        }
    }
};

class XiaokouProtoLed final : public Led {
public:
    void OnStateChanged() override {
        const auto state = Application::GetInstance().GetDeviceState();
        xk::VoiceState vs = xk::VoiceState::Idle;
        switch (state) {
            case kDeviceStateConnecting:
                vs = xk::VoiceState::Connecting;
                break;
            case kDeviceStateListening:
                vs = xk::VoiceState::Listening;
                break;
            case kDeviceStateSpeaking:
            case kDeviceStateNotifying:
                vs = xk::VoiceState::Speaking;
                break;
            default:
                vs = xk::VoiceState::Idle;
                break;
        }
        const uint32_t now_ms = static_cast<uint32_t>(esp_timer_get_time() / 1000);
        XiaokouEventBus().publish(xk::Event::voice_state(vs, now_ms));
    }
};

class XiaokouProto : public WifiBoard {
public:
    XiaokouProto() {
        boot_button_.OnClick([this]() {
            auto& app = Application::GetInstance();
            const auto state = app.GetDeviceState();
            if (state == kDeviceStateIdle || state == kDeviceStateNotifying) {
                if (state == kDeviceStateIdle && XiaokouBrainIsStarted() &&
                    !XiaokouBrainIsNetworkOnline()) {
                    const uint32_t now_ms = static_cast<uint32_t>(esp_timer_get_time() / 1000);
                    XiaokouEventBus().publish(
                        xk::Event::wake_word(xk::WakeSource::Button, "boot_offline", now_ms));
                } else {
                    app.StartListening();
                }
            } else if (state == kDeviceStateStarting && XiaokouBrainIsStarted() &&
                       !XiaokouBrainIsNetworkOnline()) {
                const uint32_t now_ms = static_cast<uint32_t>(esp_timer_get_time() / 1000);
                XiaokouEventBus().publish(
                    xk::Event::wake_word(xk::WakeSource::Button, "boot_offline", now_ms));
            } else if (state == kDeviceStateListening) {
                GetAudioCodec()->MarkListenStop();
                app.StopListening();
            } else if (state == kDeviceStateWifiConfiguring || state == kDeviceStateAudioTesting ||
                       state == kDeviceStateSpeaking) {
                app.ToggleChatState();
            }
        });
        boot_button_.OnLongPress([this]() {
            Application::GetInstance().Schedule([this]() {
                if (!IsInWifiConfigMode()) {
                    EnterWifiConfigMode();
                }
            });
        });
        mute_button_.OnClick([this]() {
            Application::GetInstance().Schedule([this]() { GetAudioCodec()->ToggleMute(); });
        });

        // M3-A：双臂 MG90S 舵机底座 + `servo` 串口调试命令（USB-Serial-JTAG）。
        auto& servo = xk::hal::esp::ServoSubsystem::Instance();
        xk::hal::esp::ServoSubsystemConfig servo_config;
        servo_config.arm_left_pin = kArmLeftPwm;
        servo_config.arm_right_pin = kArmRightPwm;
        const esp_err_t servo_err = servo.Start(servo_config);

        // M3-B：头部 2×SCS0009 总线舵机、动作原语、被掰头保护与 self.robot.* MCP 工具。
        auto& head = xk::hal::esp::HeadSubsystem::Instance();
        xk::hal::esp::HeadSubsystemConfig head_config;
        head_config.tx_pin = kScsTx;
        head_config.rx_pin = kScsRx;
        head_config.baud_rate = kScsBaudRate;
        head.SetExpressionSink(
            [](const char* expression_id) { XiaokouRequestFaceExpression(expression_id); });
        head.SetGuardEventSink([](bool grabbed, float peak_load) {
            const uint32_t now_ms = static_cast<uint32_t>(esp_timer_get_time() / 1000);
            XiaokouEventBus().publish(xk::Event::head_grab(grabbed, peak_load, now_ms));
        });
        const esp_err_t head_err = head.Start(head_config);
        StartXiaokouPeripherals();
        RegisterXiaokouRobotTools();
        StartXiaokouApps();
        StartXiaokouBrain();
        // M7：小叩总线 MQTTS 遥测上报（凭据在 NVS xk_bus，串口 `bus` 命令配置）。
        StartXiaokouDeviceBus();

        if (servo_err != ESP_OK) {
            ESP_LOGE(kTag, "servo subsystem start failed: %s", esp_err_to_name(servo_err));
        } else if (servo.StartConsole() != ESP_OK) {
            ESP_LOGW(kTag, "servo console unavailable (UART/USB-Serial-JTAG busy?)");
        }
        if (head_err != ESP_OK) {
            ESP_LOGE(kTag, "head subsystem start failed: %s", esp_err_to_name(head_err));
        }
    }

    Led* GetLed() override {
        static XiaokouProtoLed led;
        return &led;
    }

    void SetNetworkEventCallback(NetworkEventCallback callback) override {
        WifiBoard::SetNetworkEventCallback(
            [cb = std::move(callback)](NetworkEvent event, const std::string& data) {
                const uint32_t now_ms = static_cast<uint32_t>(esp_timer_get_time() / 1000);
                if (event == NetworkEvent::Connected) {
                    XiaokouAppsNetwork(true);
                    XiaokouEventBus().publish(xk::Event::network_state(true, now_ms));
                } else if (event == NetworkEvent::Disconnected ||
                           event == NetworkEvent::Scanning ||
                           event == NetworkEvent::WifiConfigModeEnter) {
                    XiaokouAppsNetwork(false);
                    XiaokouEventBus().publish(xk::Event::network_state(false, now_ms));
                }
                if (cb) {
                    cb(event, data);
                }
            });
    }

    XiaokouProtoAudioCodec* GetAudioCodec() override {
        static XiaokouProtoAudioCodec codec;
        return &codec;
    }

    Display* GetDisplay() override { return &XiaokouScreen::Instance(); }
    Backlight* GetBacklight() override {
#if CONFIG_XIAOKOU_PROTO_LCD
        return &XiaokouScreen::Instance();
#else
        return nullptr;
#endif
    }

private:
    Button boot_button_{kBootButton, false, 2000};
    Button mute_button_{kMuteButton};
};

}  // namespace

bool XiaokouScreen::SetEmotion(const char* emotion) {
    if (emotion == nullptr || emotion[0] == '\0') {
        return false;
    }
    const auto state = Application::GetInstance().GetDeviceState();
    if (state == kDeviceStateWifiConfiguring || state == kDeviceStateActivating ||
        state == kDeviceStateStarting) {
        return false;
    }
    xk::face::Expression expr{};
    if (!xk::llm_emotion_from_tag(emotion, expr)) {
        return false;
    }
    if (std::strcmp(emotion, "neutral") == 0 && state != kDeviceStateSpeaking) {
        return false;
    }
    const uint32_t now_ms = static_cast<uint32_t>(esp_timer_get_time() / 1000);
    XiaokouEventBus().publish(xk::Event::llm_emotion(expr, 1.0f, now_ms));
    return true;
}

esp_err_t XiaokouAudioTone16Bit(int freq_hz, int duration_ms, int volume) {
    auto* codec = static_cast<XiaokouProtoAudioCodec*>(Board::GetInstance().GetAudioCodec());
    if (codec == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }
    return codec->PlayTone16Bit(freq_hz, duration_ms, volume);
}

bool XiaokouCodecPlaySfx(xk::effects::SfxId id, int volume_override) {
    auto* codec = static_cast<XiaokouProtoAudioCodec*>(Board::GetInstance().GetAudioCodec());
    if (codec == nullptr) {
        return false;
    }
    return codec->PlaySfx(id, volume_override);
}

void XiaokouSetMicMuted(bool muted) {
    static_cast<XiaokouProtoAudioCodec*>(Board::GetInstance().GetAudioCodec())->SetMicMuted(muted);
}

bool XiaokouMicMuted() {
    return static_cast<XiaokouProtoAudioCodec*>(Board::GetInstance().GetAudioCodec())->MicMuted();
}

bool XiaokouCodecPlaySpeech(const uint8_t* data, size_t size, bool timer_prompt) {
    return static_cast<XiaokouProtoAudioCodec*>(Board::GetInstance().GetAudioCodec())
        ->PlaySpeech(data, size, timer_prompt);
}

DECLARE_BOARD(XiaokouProto);
