#include "xiaokou_peripherals.h"

#include "application.h"
#include "assets/lang_config.h"
#include "audio_codec.h"
#include "board.h"
#include "config.h"
#include "xiaokou_core/face/face_engine.h"
#include "xiaokou_hal_esp/peripherals.h"

#include <driver/ledc.h>
#include <esp_console.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <led_strip.h>

#include <algorithm>
#include <atomic>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <mutex>
#include <string_view>
#include <vector>

namespace {

using namespace xk;
using namespace xk::hal;
using namespace xk::hal::esp;

constexpr char kTag[] = "XiaokouPeripherals";
constexpr int kLedCount = 8;
constexpr uint8_t kMaxLedChannel = 255 * 30 / 100;
constexpr int64_t kLedTestUs = 2'000'000;
constexpr int64_t kVibeTestUs = 250'000;
constexpr unsigned kVibeDuty = 180;  // 8-bit PWM
constexpr ledc_channel_t kVibeChannel = LEDC_CHANNEL_2;
constexpr ledc_timer_t kVibeTimer = LEDC_TIMER_1;
constexpr const char* kTouchNames[] = {"head", "back", "chin"};

enum class LedTest { None, Off, Red, Green, Blue, White };
enum class VibeTest { None, Off, Pulse };

const char* GestureName(GestureDir direction) {
    switch (direction) {
        case GestureDir::Left:
            return "left";
        case GestureDir::Right:
            return "right";
        case GestureDir::Up:
            return "up";
        case GestureDir::Down:
            return "down";
        default:
            return "none";
    }
}

void ReportInit(const char* name, esp_err_t result) {
    if (result != ESP_OK) {
        ESP_LOGW(kTag, "%s init: %s", name, esp_err_to_name(result));
    }
}

struct Readings {
    sensors::Ld2450Report radar{};
    sensors::RadarTrack track{};
    uint32_t radar_bytes{};
    uint32_t radar_framing_errors{};
    int64_t radar_received_us{};
    float gaze{};
    float left_eye{};
    float right_eye{};
    Apds9960Data apds{};
    Aht20Data aht{};
    TouchPads::Readings touch{};
};

// M2-A 音频链路诊断：扬声器正弦音 + 双麦声学回环。
// `audio tone` 只发声；`audio selftest` 在发声的同时采麦克风，用 RMS 与 Goertzel
// 幅值判断喇叭是否真的在响，从而无需人耳即可在台架上自动判定外放链路。
constexpr int kToneChunkSamples = 480;  // 10 ms @ 48 kHz
constexpr int kMicFrameSamples = 320;   // 20 ms @ 16 kHz
constexpr int kToneAmplitude = 20000;   // PCM16 峰值，约 -4 dBFS
constexpr int kToneDefaultHz = 1000;
constexpr int kToneDefaultMs = 1000;
constexpr int kToneDefaultVolume = 50;
constexpr int kMicWarmupFrames = 10;
constexpr double kPi = 3.14159265358979323846;

struct ToneRequest {
    AudioCodec* codec{};
    int freq_hz{kToneDefaultHz};
    int duration_ms{kToneDefaultMs};
    int volume{kToneDefaultVolume};
    std::atomic<bool> done{false};
};

struct MicStats {
    int frames{};
    double mean{};
    double rms{};
    double rms_max{};
    double mag_50{};
    double mag_100{};
    double mag_500{};
    double mag_1k{};
    double mag_2k{};
    double mag_4k{};
};

double GoertzelMagnitude(const int16_t* samples, int count, int sample_rate, int freq_hz);

// 采样走 AudioService::ReadAudioData，借用服务自己的输入使能与时间戳管理，
// 避免 AudioService 的电源计时器在采集过程中把麦克风关掉。
MicStats CaptureMic(AudioService& audio, int frames, int warmup_frames) {
    MicStats stats;
    std::vector<int16_t> frame(kMicFrameSamples);
    double sum_sample = 0.0;
    double sum_square = 0.0;
    double sum_50 = 0.0;
    double sum_100 = 0.0;
    double sum_500 = 0.0;
    double sum_1k = 0.0;
    double sum_2k = 0.0;
    double sum_4k = 0.0;
    int64_t sample_count = 0;
    for (int index = 0; index < frames; ++index) {
        std::fill(frame.begin(), frame.end(), 0);
        if (!audio.ReadAudioData(frame, kMicSampleRate, kMicFrameSamples)) {
            break;
        }
        double frame_sum = 0.0;
        double frame_square = 0.0;
        for (const int16_t sample : frame) {
            frame_sum += sample;
            frame_square += static_cast<double>(sample) * sample;
        }
        const double rms = std::sqrt(frame_square / static_cast<double>(frame.size()));
        if (index < warmup_frames) {
            continue;
        }
        sum_sample += frame_sum;
        sum_square += frame_square;
        sample_count += static_cast<int64_t>(frame.size());
        sum_50 += GoertzelMagnitude(frame.data(), static_cast<int>(frame.size()), kMicSampleRate, 50);
        sum_100 +=
            GoertzelMagnitude(frame.data(), static_cast<int>(frame.size()), kMicSampleRate, 100);
        sum_500 +=
            GoertzelMagnitude(frame.data(), static_cast<int>(frame.size()), kMicSampleRate, 500);
        sum_1k +=
            GoertzelMagnitude(frame.data(), static_cast<int>(frame.size()), kMicSampleRate, 1000);
        sum_2k +=
            GoertzelMagnitude(frame.data(), static_cast<int>(frame.size()), kMicSampleRate, 2000);
        sum_4k +=
            GoertzelMagnitude(frame.data(), static_cast<int>(frame.size()), kMicSampleRate, 4000);
        stats.rms_max = std::max(stats.rms_max, rms);
        ++stats.frames;
    }
    if (stats.frames > 0 && sample_count > 0) {
        stats.mean = sum_sample / static_cast<double>(sample_count);
        stats.rms = std::sqrt(sum_square / static_cast<double>(sample_count));
        stats.mag_50 = sum_50 / stats.frames;
        stats.mag_100 = sum_100 / stats.frames;
        stats.mag_500 = sum_500 / stats.frames;
        stats.mag_1k = sum_1k / stats.frames;
        stats.mag_2k = sum_2k / stats.frames;
        stats.mag_4k = sum_4k / stats.frames;
    }
    return stats;
}

void PrintMicStats(const char* label, const MicStats& stats) {
    std::printf(
        "[audio] %s frames=%d mean=%.1f rms=%.1f rms_max=%.1f "
        "mags50_100_500_1k_2k_4k=%.2f/%.2f/%.2f/%.2f/%.2f/%.2f\n",
        label, stats.frames, stats.mean, stats.rms, stats.rms_max, stats.mag_50, stats.mag_100,
        stats.mag_500, stats.mag_1k, stats.mag_2k, stats.mag_4k);
}

void ToneTask(void* arg) {
    auto* request = static_cast<ToneRequest*>(arg);
    AudioCodec* codec = request->codec;
    const int previous_volume = codec->output_volume();
    codec->SetOutputVolume(std::clamp(request->volume, 1, 100));
    codec->EnableOutput(true);

    std::vector<int16_t> chunk(kToneChunkSamples);
    const double step = 2.0 * kPi * request->freq_hz / kSpeakerSampleRate;
    double phase = 0.0;
    const int frames = std::max(1, request->duration_ms / 10);
    for (int frame = 0; frame < frames; ++frame) {
        for (int i = 0; i < kToneChunkSamples; ++i) {
            chunk[i] = static_cast<int16_t>(std::lrint(kToneAmplitude * std::sin(phase)));
            phase += step;
            if (phase >= 2.0 * kPi) {
                phase -= 2.0 * kPi;
            }
        }
        codec->OutputData(chunk);
    }

    codec->SetOutputVolume(previous_volume);
    codec->EnableOutput(false);
    request->done.store(true);
    vTaskDelete(nullptr);
}

double GoertzelMagnitude(const int16_t* samples, int count, int sample_rate, int freq_hz) {
    const double omega = 2.0 * kPi * freq_hz / sample_rate;
    const double coeff = 2.0 * std::cos(omega);
    double s1 = 0.0;
    double s2 = 0.0;
    for (int i = 0; i < count; ++i) {
        const double s0 = samples[i] + coeff * s1 - s2;
        s2 = s1;
        s1 = s0;
    }
    const double power = s1 * s1 + s2 * s2 - coeff * s1 * s2;
    return std::sqrt(std::max(0.0, power)) / count;
}

esp_err_t StartTone(AudioCodec* codec, int freq_hz, int duration_ms, int volume,
                    ToneRequest** request_out) {
    auto* request = new ToneRequest{codec, freq_hz, duration_ms, volume, {}};
    if (xTaskCreate(&ToneTask, "xk_audio_tone", 4096, request, 5, nullptr) != pdPASS) {
        delete request;
        return ESP_ERR_NO_MEM;
    }
    *request_out = request;
    return ESP_OK;
}

void WaitTone(ToneRequest* request) {
    while (!request->done.load()) {
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    delete request;
}

// AudioService 的电源计时器在输入/输出都关闭后才会自行停止。先静默一小会儿，
// 避免它在测试中途把 codec 的输入或输出关掉（直接操作 codec 不会刷新它的时间戳）。
void QuiesceAudioPowerTimer(AudioCodec* codec) {
    if (codec->input_enabled()) {
        codec->EnableInput(false);
    }
    if (codec->output_enabled()) {
        codec->EnableOutput(false);
    }
    vTaskDelay(pdMS_TO_TICKS(1600));
}

class Peripherals {
public:
    void Start() {
        const esp_err_t radar_err = radar_.start(UART_NUM_2, kRadarRx);
        ReportInit("LD2450 UART2", radar_err);
        radar_ready_ = radar_err == ESP_OK;
        ReportInit("touch", touch_.start({kTouchHead, kTouchBack, kTouchChin}));

        i2c_master_bus_config_t i2c_config{};
        i2c_config.i2c_port = I2C_NUM_0;
        i2c_config.sda_io_num = kSensorSda;
        i2c_config.scl_io_num = kSensorScl;
        i2c_config.clk_source = I2C_CLK_SRC_DEFAULT;
        i2c_config.glitch_ignore_cnt = 7;
        i2c_config.flags.enable_internal_pullup = true;
        const esp_err_t i2c_err = i2c_new_master_bus(&i2c_config, &i2c_bus_);
        ReportInit("I2C", i2c_err);
        if (i2c_err == ESP_OK) {
            ReportInit("APDS-9960", apds_.attach(i2c_bus_));
            ReportInit("AHT20", aht_.attach(i2c_bus_));
        }

        ReportInit("WS2812B", InitStrip());
        const esp_err_t vibe_err = InitVibe();
        ReportInit("vibration", vibe_err);
        vibe_ready_ = vibe_err == ESP_OK;
        if (xTaskCreatePinnedToCore(&Task, "xk_sensors", 5120, this, 4, nullptr, 0) != pdPASS) {
            ESP_LOGE(kTag, "sensor task could not be created");
            return;
        }

        Register("radar", "dump | probe", "LD2450 slots, eye tracking and UART signal",
                 &RadarCommand);
        Register("i2c", "scan", "Scan the prototype I2C bus", &I2cCommand);
        Register("sensors", "dump", "APDS-9960, AHT20 and touch readings", &SensorsCommand);
        Register("touch", "dump | calibrate", "Read or calibrate the three touch pads",
                 &TouchCommand);
        Register("led", "test [red|green|blue|white] | off", "Test the eight WS2812B pixels",
                 &LedCommand);
        Register("vibe", "test | off", "Test the vibration PWM output", &VibeCommand);
        Register("audio", "status | play [name] | mic [ms] | tone [Hz] [ms] [vol] | selftest",
                 "Inspect the audio path and verify speaker output with the microphones",
                 &AudioCommand);
    }

private:
    using Command = int (*)(void*, int, char**);

    void Register(const char* name, const char* hint, const char* help, Command callback) {
        esp_console_cmd_t cmd{};
        cmd.command = name;
        cmd.hint = hint;
        cmd.help = help;
        cmd.func_w_context = callback;
        cmd.context = this;
        ReportInit(name, esp_console_cmd_register(&cmd));
    }

    esp_err_t InitStrip() {
        led_strip_config_t strip_config{};
        strip_config.strip_gpio_num = kAmbientLed;
        strip_config.max_leds = kLedCount;
        strip_config.led_model = LED_MODEL_WS2812;
        strip_config.color_component_format = LED_STRIP_COLOR_COMPONENT_FMT_GRB;
        led_strip_rmt_config_t rmt_config{};
        rmt_config.resolution_hz = 10'000'000;
        const esp_err_t err = led_strip_new_rmt_device(&strip_config, &rmt_config, &strip_);
        return err == ESP_OK ? led_strip_clear(strip_) : err;
    }

    esp_err_t InitVibe() {
        ledc_timer_config_t timer{};
        timer.speed_mode = LEDC_LOW_SPEED_MODE;
        timer.duty_resolution = LEDC_TIMER_8_BIT;
        timer.timer_num = kVibeTimer;
        timer.freq_hz = 1000;
        timer.clk_cfg = LEDC_USE_XTAL_CLK;
        const esp_err_t err = ledc_timer_config(&timer);
        if (err != ESP_OK) {
            return err;
        }
        ledc_channel_config_t channel{};
        channel.gpio_num = kVibrationPwm;
        channel.speed_mode = LEDC_LOW_SPEED_MODE;
        channel.channel = kVibeChannel;
        channel.timer_sel = kVibeTimer;
        return ledc_channel_config(&channel);
    }

    static void Task(void* arg) { static_cast<Peripherals*>(arg)->PollLoop(); }

    void PollLoop() {
        TickType_t tick = xTaskGetTickCount();
        int64_t previous = esp_timer_get_time();
        while (true) {
            const int64_t now = esp_timer_get_time();
            const auto now_ms = static_cast<uint32_t>(now / 1000);
            RadarFrame frame;
            PollRadarProbe(now);
            if (radar_bias_until_us_ == 0) {
                for (int budget = 8; budget > 0 && radar_.poll(frame); --budget) {
                    tracker_.update(frame, now_ms);
                }
            }
            const auto track = tracker_.track(now_ms);
            face_.set_gaze(track.gaze_x, 0.0f);
            face_.update((now - previous) / 1'000'000.0f);
            previous = now;

            PollOutputs(now);
            if (calibrate_.exchange(false)) {
                touch_.calibrate();
            }
            touch_.poll();
            TouchEvent event;
            while (touch_.poll_event(event)) {
                ESP_LOGI(kTag, "touch %s %s", kTouchNames[static_cast<int>(event.zone)],
                         event.action == TouchAction::Down ? "down" : "up");
            }

            GestureState gesture;
            if (apds_.poll(gesture) && gesture.direction != GestureDir::None) {
                ESP_LOGI(kTag, "APDS-9960 gesture %s", GestureName(gesture.direction));
            }
            aht_.poll();
            PollI2cScan();

            {
                const std::lock_guard<std::mutex> lock(readings_mutex_);
                const auto& face_frame = face_.frame();
                readings_ = {radar_.report(),       track,
                             radar_.rx_bytes(),     radar_.framing_errors(),
                             radar_.received_us(),  face_frame.gaze_x,
                             face_frame.eyes[0].cx, face_frame.eyes[1].cx,
                             apds_.data(),          aht_.data(),
                             touch_.data()};
            }
            vTaskDelayUntil(&tick, pdMS_TO_TICKS(20));
        }
    }

    void PollRadarProbe(int64_t now) {
        const bool requested = radar_probe_.exchange(false);
        if (requested && radar_probe_until_us_ == 0 && radar_bias_until_us_ == 0) {
            const esp_err_t err = uart_detect_bitrate_start(UART_NUM_2, nullptr);
            if (err != ESP_OK) {
                std::printf("[radar] probe failed: %s\n", esp_err_to_name(err));
                return;
            }
            radar_probe_until_us_ = now + 300'000;
        }
        if (radar_probe_until_us_ != 0 && now >= radar_probe_until_us_) {
            uart_bitrate_res_t measured{};
            const esp_err_t err = uart_detect_bitrate_stop(UART_NUM_2, false, &measured);
            radar_probe_until_us_ = 0;
            const uint32_t ticks = measured.low_period + measured.high_period;
            const uint32_t estimate =
                measured.edge_cnt > 3 && ticks > 0 ? (2u * measured.clk_freq_hz) / ticks : 0;
            const int rx_level = gpio_get_level(kRadarRx);
            std::printf("[radar] probe gpio=%d idle=%d edges=%" PRIu32 " estimated_bps=%" PRIu32
                        " result=%s\n",
                        kRadarRx, rx_level, measured.edge_cnt, estimate, esp_err_to_name(err));
            if (err == ESP_OK && measured.edge_cnt == 0 && !radar_.online() &&
                gpio_set_pull_mode(kRadarRx, GPIO_PULLDOWN_ONLY) == ESP_OK) {
                radar_bias_until_us_ = now + 20'000;
            }
        }
        if (radar_bias_until_us_ != 0 && now >= radar_bias_until_us_) {
            const int biased = gpio_get_level(kRadarRx);
            gpio_set_pull_mode(kRadarRx, GPIO_PULLUP_ONLY);
            // The temporary low bias can produce a UART break or a spurious byte.
            uart_flush_input(UART_NUM_2);
            radar_bias_until_us_ = 0;
            std::printf("[radar] weak_pulldown_level=%d\n", biased);
        }
    }

    void PollI2cScan() {
        if (i2c_scan_.exchange(false) && scan_address_ == 0) {
            scan_address_ = 0x08;
            scan_found_ = 0;
        }
        if (scan_address_ == 0) {
            return;
        }
        // Keep probes on the task that owns the bus, one address per cycle.
        const esp_err_t err = i2c_master_probe(i2c_bus_, scan_address_, 50);
        if (err == ESP_OK) {
            std::printf("[i2c] found 0x%02X\n", scan_address_);
            ++scan_found_;
        } else if (err != ESP_ERR_NOT_FOUND) {
            std::printf("[i2c] scan failed at 0x%02X: %s\n", scan_address_, esp_err_to_name(err));
            scan_address_ = 0;
            return;
        }
        if (++scan_address_ > 0x77) {
            std::printf("[i2c] devices=%u\n", scan_found_);
            scan_address_ = 0;
        }
    }

    esp_err_t SetPixels(LedTest color) {
        if (color == LedTest::Off) {
            return led_strip_clear(strip_);
        }
        const uint8_t r = color == LedTest::Red || color == LedTest::White ? kMaxLedChannel : 0;
        const uint8_t g = color == LedTest::Green || color == LedTest::White ? kMaxLedChannel : 0;
        const uint8_t b = color == LedTest::Blue || color == LedTest::White ? kMaxLedChannel : 0;
        for (int pixel = 0; pixel < kLedCount; ++pixel) {
            const esp_err_t err = led_strip_set_pixel(strip_, pixel, r, g, b);
            if (err != ESP_OK) {
                return err;
            }
        }
        return led_strip_refresh(strip_);
    }

    void PollOutputs(int64_t now) {
        auto led = led_request_.exchange(LedTest::None);
        if (led == LedTest::None && led_until_us_ != 0 && now >= led_until_us_) {
            led = LedTest::Off;
        }
        if (led != LedTest::None) {
            const esp_err_t err = SetPixels(led);
            led_until_us_ = err == ESP_OK && led != LedTest::Off ? now + kLedTestUs : 0;
            ESP_LOGI(kTag, "LED GPIO%d %s pixels=%d channel_max=%u result=%s", kAmbientLed,
                     led == LedTest::Off ? "off" : "test", kLedCount, kMaxLedChannel,
                     esp_err_to_name(err));
        }

        auto vibe = vibe_request_.exchange(VibeTest::None);
        if (vibe == VibeTest::None && vibe_until_us_ != 0 && now >= vibe_until_us_) {
            vibe = VibeTest::Off;
        }
        if (vibe != VibeTest::None) {
            const unsigned duty = vibe == VibeTest::Pulse ? kVibeDuty : 0;
            esp_err_t err = ledc_set_duty(LEDC_LOW_SPEED_MODE, kVibeChannel, duty);
            if (err == ESP_OK) {
                err = ledc_update_duty(LEDC_LOW_SPEED_MODE, kVibeChannel);
            }
            vibe_until_us_ = err == ESP_OK && duty != 0 ? now + kVibeTestUs : 0;
            ESP_LOGI(kTag, "vibe GPIO%d frequency=%" PRIu32 " duty=%u result=%s", kVibrationPwm,
                     ledc_get_freq(LEDC_LOW_SPEED_MODE, kVibeTimer), duty, esp_err_to_name(err));
        }
    }

    Readings Snapshot() {
        const std::lock_guard<std::mutex> lock(readings_mutex_);
        return readings_;
    }

    static bool IsCommand(int argc, char** argv, const char* action) {
        return argc == 2 && std::strcmp(argv[1], action) == 0;
    }

    static int RadarCommand(void* context, int argc, char** argv) {
        auto& self = *static_cast<Peripherals*>(context);
        if (IsCommand(argc, argv, "probe")) {
            if (!self.radar_ready_) {
                std::puts("[radar] UART unavailable");
                return 1;
            }
            self.radar_probe_.store(true);
            std::puts("[radar] probing UART2 RX");
            return 0;
        }
        if (!IsCommand(argc, argv, "dump")) {
            std::puts("usage: radar dump | probe");
            return 1;
        }
        const auto data = self.Snapshot();
        const int64_t age = data.radar_received_us != 0
                                ? (esp_timer_get_time() - data.radar_received_us) / 1000
                                : -1;
        std::printf("[radar] online=%d bytes=%" PRIu32 " frames=%" PRIu32 " framing_errors=%" PRIu32
                    " age_ms=%" PRId64 " targets=%d\n",
                    age >= 0 && age < 500, data.radar_bytes, data.radar.frame.sequence,
                    data.radar_framing_errors, age, data.radar.frame.target_count);
        for (unsigned i = 0; i < data.radar.slots.size(); ++i) {
            const auto& slot = data.radar.slots[i];
            std::printf(
                "[radar] slot=%u present=%d x_mm=%d y_mm=%d speed_cm_s=%d resolution_mm=%u\n",
                i + 1, slot.present(), slot.x_mm, slot.y_mm, slot.speed_cm_s, slot.resolution_mm);
        }
        std::printf(
            "[radar] selected=%d visible=%d x_m=%+.3f y_m=%+.3f angle_deg=%+.1f "
            "gaze_target=%+.3f gaze_x=%+.3f eye_cx=(%.4f,%.4f)\n",
            data.track.active, data.track.visible, data.track.position.x, data.track.position.y,
            data.track.angle_deg, data.track.gaze_x, data.gaze, data.left_eye, data.right_eye);
        return 0;
    }

    static int I2cCommand(void* context, int argc, char** argv) {
        if (!IsCommand(argc, argv, "scan")) {
            std::puts("usage: i2c scan");
            return 1;
        }
        auto& self = *static_cast<Peripherals*>(context);
        if (self.i2c_bus_ == nullptr) {
            std::puts("[i2c] bus unavailable");
            return 1;
        }
        self.i2c_scan_.store(true);
        std::puts("[i2c] scanning");
        return 0;
    }

    static void PrintTouch(const TouchPads::Readings& data) {
        for (int i = 0; i < TouchPads::kCount; ++i) {
            const auto& pad = data[i];
            std::printf("[touch] %s ready=%d raw=%" PRIu32
                        " baseline=%.1f delta=%+.1f%% "
                        "pressed=%d transitions=%" PRIu32 "\n",
                        kTouchNames[i], pad.ready, pad.raw, pad.baseline, pad.change * 100.0f,
                        pad.pressed, pad.transitions);
        }
    }

    static int SensorsCommand(void* context, int argc, char** argv) {
        if (!IsCommand(argc, argv, "dump")) {
            std::puts("usage: sensors dump");
            return 1;
        }
        const auto data = static_cast<Peripherals*>(context)->Snapshot();
        const auto& apds = data.apds;
        std::printf(
            "[apds] online=%d id=0x%02X proximity_valid=%d proximity=%u peak=%u light_valid=%d "
            "saturated=%d rgbc=(%u,%u,%u,%u) lux_est=%.1f gesture=%s gestures=%" PRIu32
            " enter=%u exit=%u fifo_samples=%" PRIu32 " fifo_overflows=%" PRIu32 " windows=%" PRIu32
            " delta_ud=%+d delta_lr=%+d\n",
            apds.online, apds.id, apds.proximity_valid, apds.proximity, apds.proximity_peak,
            apds.light_valid, apds.light_saturated, apds.red, apds.green, apds.blue, apds.clear,
            apds.lux_estimate, GestureName(apds.last_gesture), apds.gestures, apds.gesture_enter,
            apds.gesture_exit, apds.fifo_samples, apds.fifo_overflows, apds.gesture_windows,
            apds.vertical_delta, apds.horizontal_delta);
        const auto& aht = data.aht;
        const int64_t age =
            aht.sampled_us != 0 ? (esp_timer_get_time() - aht.sampled_us) / 1000 : -1;
        std::printf("[aht] valid=%d temp_c=%.2f rh=%.2f age_ms=%" PRId64 " samples=%" PRIu32
                    " errors=%" PRIu32 " crc_errors=%" PRIu32 "\n",
                    aht.valid, aht.temperature_c, aht.humidity_percent, age, aht.samples,
                    aht.errors, aht.crc_errors);
        PrintTouch(data.touch);
        return 0;
    }

    static int TouchCommand(void* context, int argc, char** argv) {
        auto& self = *static_cast<Peripherals*>(context);
        if (IsCommand(argc, argv, "calibrate")) {
            self.calibrate_.store(true);
            std::puts("[touch] calibrating, keep all three pads clear");
        } else if (IsCommand(argc, argv, "dump")) {
            PrintTouch(self.Snapshot().touch);
        } else {
            std::puts("usage: touch dump | calibrate");
            return 1;
        }
        return 0;
    }

    static int LedCommand(void* context, int argc, char** argv) {
        auto& self = *static_cast<Peripherals*>(context);
        if (self.strip_ == nullptr) {
            std::puts("[led] output unavailable");
            return 1;
        }
        if (IsCommand(argc, argv, "off")) {
            self.led_request_.store(LedTest::Off);
            return 0;
        }
        constexpr const char* colors[] = {"red", "green", "blue", "white"};
        constexpr LedTest tests[] = {LedTest::Red, LedTest::Green, LedTest::Blue, LedTest::White};
        if ((argc == 2 || argc == 3) && std::strcmp(argv[1], "test") == 0) {
            const char* color = argc == 3 ? argv[2] : "white";
            for (unsigned i = 0; i < std::size(colors); ++i) {
                if (std::strcmp(color, colors[i]) == 0) {
                    self.led_request_.store(tests[i]);
                    return 0;
                }
            }
        }
        std::puts("usage: led test [red|green|blue|white] | off");
        return 1;
    }

    static int VibeCommand(void* context, int argc, char** argv) {
        auto& self = *static_cast<Peripherals*>(context);
        if (!self.vibe_ready_) {
            std::puts("[vibe] output unavailable");
            return 1;
        }
        if (IsCommand(argc, argv, "test")) {
            self.vibe_request_.store(VibeTest::Pulse);
        } else if (IsCommand(argc, argv, "off")) {
            self.vibe_request_.store(VibeTest::Off);
        } else {
            std::puts("usage: vibe test | off");
            return 1;
        }
        return 0;
    }

    static void WaitPlaybackIdle(AudioService& audio, int timeout_ms) {
        const int steps = timeout_ms / 100;
        for (int step = 0; step < steps && !audio.IsPlaybackIdle(); ++step) {
            vTaskDelay(pdMS_TO_TICKS(100));
        }
    }

    static int RunAudioSelfTest(AudioCodec* codec, int freq_hz, int volume) {
        constexpr int kBaselineMs = 800;
        constexpr int kChimeMs = 3000;
        constexpr int kToneMs = 1500;
        if (freq_hz < 100 || freq_hz > 8000 || volume < 1 || volume > 100) {
            std::puts("usage: audio selftest [100-8000 Hz] [1-100 volume]");
            return 1;
        }
        const DeviceState state = Application::GetInstance().GetDeviceState();
        if (state != kDeviceStateIdle && state != kDeviceStateWifiConfiguring) {
            std::printf("[audio] selftest needs an idle device, current state=%d\n",
                        static_cast<int>(state));
            return 1;
        }
        auto& audio = Application::GetInstance().GetAudioService();
        std::printf(
            "[audio] selftest begin freq_hz=%d volume=%d amplitude=%d baseline_ms=%d chime_ms=%d "
            "tone_ms=%d\n",
            freq_hz, volume, kToneAmplitude, kBaselineMs, kChimeMs, kToneMs);

        // 等上一次提示音播完，避免把它的声音算进静音基线。
        WaitPlaybackIdle(audio, 15000);
        const MicStats baseline = CaptureMic(audio, kBaselineMs / 20, kMicWarmupFrames);
        PrintMicStats("baseline", baseline);

        // 阶段 1：走 AudioService 的本地提示音播放链路（解码→重采样→I2S→功放）。
        audio.PlaySound(Lang::Sounds::OGG_SUCCESS);
        const MicStats chime = CaptureMic(audio, kChimeMs / 20, 0);
        PrintMicStats("chime", chime);

        // 阶段 2：绕过解码，直接向 I2S 写 1 kHz 正弦，用频率选择性做交叉验证。
        WaitPlaybackIdle(audio, 15000);
        ToneRequest* request = nullptr;
        if (StartTone(codec, freq_hz, kToneMs, volume, &request) != ESP_OK) {
            std::puts("[audio] tone task could not start");
            return 1;
        }
        const MicStats tone = CaptureMic(audio, kToneMs / 20, 2);
        WaitTone(request);
        PrintMicStats("tone", tone);

        const double floor = std::max(baseline.rms, 30.0);
        const bool chime_detected =
            chime.frames > 0 && chime.rms_max > std::max(floor * 3.0, 300.0);
        const bool tone_detected =
            tone.frames > 0 && tone.rms > std::max(floor * 2.5, 200.0) &&
            tone.mag_1k > std::max(tone.mag_500, tone.mag_2k) * 3.0;
        const double snr_db = 20.0 * std::log10((tone.rms + 1.0) / (baseline.rms + 1.0));
        const bool passed = chime_detected && tone_detected;
        std::printf("[audio] chime_detected=%d tone_detected=%d snr_db=%.1f\n", chime_detected,
                    tone_detected, snr_db);
        std::printf("[audio] selftest RESULT=%s snr_db=%.1f tone_mag=%.2f alt_mag=%.2f\n",
                    passed ? "PASS" : "FAIL", snr_db, tone.mag_1k,
                    std::max(tone.mag_500, tone.mag_2k));
        return passed ? 0 : 1;
    }

    static int AudioCommand(void* context, int argc, char** argv) {
        (void)context;
        AudioCodec* codec = Board::GetInstance().GetAudioCodec();
        if (codec == nullptr) {
            std::puts("[audio] codec unavailable");
            return 1;
        }
        if (IsCommand(argc, argv, "status")) {
            std::printf(
                "[audio] input=%dHz output=%dHz in_channels=%d volume=%d input_enabled=%d "
                "output_enabled=%d state=%d\n",
                codec->input_sample_rate(), codec->output_sample_rate(), codec->input_channels(),
                codec->output_volume(), codec->input_enabled(), codec->output_enabled(),
                static_cast<int>(Application::GetInstance().GetDeviceState()));
            return 0;
        }
        if (argc >= 2 && std::strcmp(argv[1], "play") == 0) {
            const char* name = argc >= 3 ? argv[2] : "success";
            std::string_view sound;
            if (std::strcmp(name, "success") == 0) {
                sound = Lang::Sounds::OGG_SUCCESS;
            } else if (std::strcmp(name, "popup") == 0) {
                sound = Lang::Sounds::OGG_POPUP;
            } else if (std::strcmp(name, "welcome") == 0) {
                sound = Lang::Sounds::OGG_WELCOME;
            } else if (std::strcmp(name, "exclamation") == 0) {
                sound = Lang::Sounds::OGG_EXCLAMATION;
            } else if (std::strcmp(name, "wificonfig") == 0) {
                sound = Lang::Sounds::OGG_WIFICONFIG;
            } else {
                std::puts("usage: audio play [success|popup|welcome|exclamation|wificonfig]");
                return 1;
            }
            Application::GetInstance().GetAudioService().PlaySound(sound);
            std::printf("[audio] play %s bytes=%u\n", name, static_cast<unsigned>(sound.size()));
            return 0;
        }
        if (argc >= 2 && std::strcmp(argv[1], "mic") == 0) {
            const int duration_ms = argc >= 3 ? std::atoi(argv[2]) : 1000;
            if (duration_ms < 100 || duration_ms > 5000) {
                std::puts("usage: audio mic [100-5000 ms]");
                return 1;
            }
            auto& audio = Application::GetInstance().GetAudioService();
            const MicStats stats = CaptureMic(audio, duration_ms / 20, kMicWarmupFrames);
            PrintMicStats("mic", stats);
            return stats.frames > 0 ? 0 : 1;
        }
        if (argc >= 2 && std::strcmp(argv[1], "tone") == 0) {
            const int freq_hz = argc >= 3 ? std::atoi(argv[2]) : kToneDefaultHz;
            const int duration_ms = argc >= 4 ? std::atoi(argv[3]) : kToneDefaultMs;
            const int volume = argc >= 5 ? std::atoi(argv[4]) : kToneDefaultVolume;
            if (freq_hz < 100 || freq_hz > 10000 || duration_ms < 100 || duration_ms > 5000 ||
                volume < 1 || volume > 100) {
                std::puts("usage: audio tone [100-10000 Hz] [100-5000 ms] [1-100 volume]");
                return 1;
            }
            ToneRequest* request = nullptr;
            QuiesceAudioPowerTimer(codec);
            if (StartTone(codec, freq_hz, duration_ms, volume, &request) != ESP_OK) {
                std::puts("[audio] tone task could not start");
                return 1;
            }
            std::printf("[audio] tone start freq_hz=%d duration_ms=%d volume=%d amplitude=%d\n",
                        freq_hz, duration_ms, volume, kToneAmplitude);
            WaitTone(request);
            std::printf("[audio] tone done freq_hz=%d duration_ms=%d\n", freq_hz, duration_ms);
            return 0;
        }
        if (argc >= 2 && std::strcmp(argv[1], "selftest") == 0) {
            const int freq_hz = argc >= 3 ? std::atoi(argv[2]) : kToneDefaultHz;
            const int volume = argc >= 4 ? std::atoi(argv[3]) : kToneDefaultVolume;
            return RunAudioSelfTest(codec, freq_hz, volume);
        }
        std::puts(
            "usage: audio status | play [name] | mic [ms] | tone [Hz] [ms] [volume] | "
            "selftest [Hz] [volume]");
        return 1;
    }

    i2c_master_bus_handle_t i2c_bus_{};
    Ld2450 radar_{};
    Apds9960 apds_{};
    Aht20 aht_{};
    TouchPads touch_{};
    sensors::RadarTracker tracker_{};
    face::FaceEngine face_{};
    led_strip_handle_t strip_{};
    bool vibe_ready_{};
    bool radar_ready_{};
    int64_t led_until_us_{};
    int64_t vibe_until_us_{};
    std::atomic<LedTest> led_request_{LedTest::None};
    std::atomic<VibeTest> vibe_request_{VibeTest::None};
    std::atomic<bool> calibrate_{false};
    std::atomic<bool> radar_probe_{false};
    std::atomic<bool> i2c_scan_{false};
    int64_t radar_probe_until_us_{};
    int64_t radar_bias_until_us_{};
    unsigned scan_address_{};
    unsigned scan_found_{};
    std::mutex readings_mutex_;
    Readings readings_{};
};

}  // namespace

void StartXiaokouPeripherals() {
    static Peripherals peripherals;
    peripherals.Start();
}
