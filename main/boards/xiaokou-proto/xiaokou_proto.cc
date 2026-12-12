#include "application.h"
#include "button.h"
#include "codecs/no_audio_codec.h"
#include "config.h"
#include "wifi_board.h"
#include "xiaokou_peripherals.h"
#include "xiaokou_robot_mcp.h"

#include <esp_log.h>

#include "xiaokou_hal_esp/head_subsystem.h"
#include "xiaokou_hal_esp/servo_subsystem.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <cstdlib>

namespace {

constexpr char kTag[] = "XiaokouProto";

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

    void ToggleMute() {
        const bool muted = !muted_.load();
        muted_.store(muted);
        ESP_LOGI(kTag, "Microphone %s", muted ? "muted" : "unmuted");
    }

private:
    std::array<std::array<int32_t, 2>, AUDIO_CODEC_DMA_FRAME_NUM> stereo_buffer_{};
    std::atomic<bool> muted_{false};
    int peak_left_ = 0;
    int peak_right_ = 0;
    int measured_samples_ = 0;

    int Read(int16_t* dest, int samples) override {
        constexpr uint32_t kReadTimeoutMs = 200;
        for (int offset = 0; offset < samples;) {
            const int frames = std::min(samples - offset, AUDIO_CODEC_DMA_FRAME_NUM);
            const size_t requested = frames * sizeof(stereo_buffer_[0]);
            size_t received = 0;
            if (i2s_channel_read(rx_handle_, stereo_buffer_.data(), requested, &received,
                                 kReadTimeoutMs) != ESP_OK ||
                received != requested) {
                return 0;
            }

            if (muted_.load()) {
                std::fill_n(dest + offset, frames, 0);
                peak_left_ = peak_right_ = measured_samples_ = 0;
            } else {
                for (int i = 0; i < frames; ++i) {
                    const int left = stereo_buffer_[i][0] >> 12;
                    const int right = stereo_buffer_[i][1] >> 12;
                    peak_left_ = std::max(peak_left_, std::abs(left));
                    peak_right_ = std::max(peak_right_, std::abs(right));
                    // The uplink takes mono PCM. Average in 32 bits before clipping to PCM16.
                    dest[offset + i] = static_cast<int16_t>(
                        std::clamp((left + right) / 2, int{INT16_MIN}, int{INT16_MAX}));
                }
                measured_samples_ += frames;
                if (measured_samples_ >= kMicSampleRate) {
                    ESP_LOGI(kTag, "INMP441 peak L=%d R=%d (PCM16)",
                             std::min(peak_left_, int{INT16_MAX}),
                             std::min(peak_right_, int{INT16_MAX}));
                    peak_left_ = peak_right_ = measured_samples_ = 0;
                }
            }
            offset += frames;
        }
        return samples;
    }
};

class XiaokouProto : public WifiBoard {
public:
    XiaokouProto() {
        boot_button_.OnClick([]() {
            auto& app = Application::GetInstance();
            const auto state = app.GetDeviceState();
            if (state != kDeviceStateStarting && state != kDeviceStateActivating) {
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
        StartXiaokouPeripherals();

        // M3-B：头部 2×SCS0009 总线舵机、动作原语、被掰头保护与 self.robot.* MCP 工具。
        auto& head = xk::hal::esp::HeadSubsystem::Instance();
        xk::hal::esp::HeadSubsystemConfig head_config;
        head_config.tx_pin = kScsTx;
        head_config.rx_pin = kScsRx;
        head_config.baud_rate = kScsBaudRate;
        head.SetExpressionSink([](const char* expression_id) {
            XiaokouRequestFaceExpression(expression_id);
        });
        const esp_err_t head_err = head.Start(head_config);
        RegisterXiaokouRobotTools();

        if (servo_err != ESP_OK) {
            ESP_LOGE(kTag, "servo subsystem start failed: %s", esp_err_to_name(servo_err));
        } else if (servo.StartConsole() != ESP_OK) {
            ESP_LOGW(kTag, "servo console unavailable (UART/USB-Serial-JTAG busy?)");
        }
        if (head_err != ESP_OK) {
            ESP_LOGE(kTag, "head subsystem start failed: %s", esp_err_to_name(head_err));
        }
    }

    XiaokouProtoAudioCodec* GetAudioCodec() override {
        static XiaokouProtoAudioCodec codec;
        return &codec;
    }

private:
    // Board::GetDisplay() supplies NoDisplay and logs text prompts to the USB console.
    Button boot_button_{kBootButton, false, 2000};
    Button mute_button_{kMuteButton};
};

}  // namespace

DECLARE_BOARD(XiaokouProto);
