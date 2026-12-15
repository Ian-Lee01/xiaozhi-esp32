#include "xiaokou_peripherals.h"

#include "application.h"
#include "assets/lang_config.h"
#include "audio_codec.h"
#include "board.h"
#include "config.h"
#include "xiaokou_apps.h"
#include "xiaokou_brain.h"
#include "xiaokou_core/audio/acoustic_probe.h"
#include "xiaokou_core/events/event_bus.h"
#include "xiaokou_core/face/face_engine.h"
#include "xiaokou_core/sensors/attention.h"
#include "xiaokou_hal_esp/bmi270.h"
#include "xiaokou_hal_esp/head_subsystem.h"
#include "xiaokou_hal_esp/peripherals.h"
#include "xiaokou_screen.h"

#include <driver/ledc.h>
#include <esp_console.h>
#include <esp_log.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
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
constexpr int64_t kKnockCooldownUs = 1'500'000;
constexpr int64_t kVibeSettleUs = 150'000;
constexpr int64_t kDoaHoldUs = 650'000;

enum class LedTest { None, Off, Red, Green, Blue, White };
enum class VibeTest { None, Off, Pulse };

const char* AttentionName(sensors::AttentionSource source) {
    switch (source) {
        case sensors::AttentionSource::Radar:
            return "radar";
        case sensors::AttentionSource::Voice:
            return "voice";
        case sensors::AttentionSource::Knock:
            return "knock";
        case sensors::AttentionSource::None:
            return "none";
    }
    return "none";
}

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
    face::Expression face_expression{face::Expression::Neutral};
    float face_lid_tilt_deg{0.0f};
    face::Overlay face_overlay{face::Overlay::None};
    Bmi270Data imu{};
    HeadTrackingState head{};
    sensors::AttentionSource attention_source{};
    float eye_yaw_deg{};
    uint32_t knocks{};
    uint32_t blocked_knocks{};
    xk::audio::DoaEstimate doa{};
    int64_t doa_us{};
    uint32_t doa_frames{};
    uint32_t doa_valid{};
};

struct FaceStatus {
    face::Expression expression{face::Expression::Neutral};
    char expression_id[16]{"neutral"};
    float lid_tilt_deg{0.0f};
    face::Overlay overlay{face::Overlay::None};
};

// M2-A 音频链路诊断：扬声器正弦音 + 双麦声学回环。
// `audio tone` 只发声；`audio selftest` 在发声的同时采麦克风，用 xiaokou_core 的
// 声学回环检测（逐帧去直流 RMS + Goertzel 频率选择性）判断喇叭是否真的在响，
// 从而无需人耳即可在台架上自动判定外放链路。
constexpr int kToneChunkSamples = 480;  // 10 ms @ 48 kHz
constexpr int kMicFrameSamples = 320;   // 20 ms @ 16 kHz
constexpr int kToneAmplitude = 20000;   // PCM16 峰值，约 -4 dBFS
constexpr int kToneDefaultHz = 1000;
constexpr int kToneDefaultMs = 1000;
constexpr int kToneDefaultVolume = 50;
constexpr int kMicWarmupFrames = 10;

struct ToneRequest {
    AudioCodec* codec{};
    int freq_hz{kToneDefaultHz};
    int duration_ms{kToneDefaultMs};
    int volume{kToneDefaultVolume};
    std::atomic<bool> done{false};
};

using xk::audio::AcousticProbe;
using xk::audio::LoopbackVerdict;
using xk::audio::ProbeStats;
using xk::audio::SineTone;

class PauseIdleAudioInput {
public:
    explicit PauseIdleAudioInput(AudioService& audio)
        : audio_(audio), resume_(audio_.EnableIdleInput(false, true)) {}
    ~PauseIdleAudioInput() {
        if (resume_) {
            audio_.EnableIdleInput(true);
        }
    }

private:
    AudioService& audio_;
    bool resume_;
};

// 采样走 AudioService::ReadAudioData，借用服务自己的输入使能与时间戳管理，
// 避免 AudioService 的电源计时器在采集过程中把麦克风关掉。
ProbeStats CaptureMic(AudioService& audio, int frames, int warmup_frames) {
    AcousticProbe probe(kMicSampleRate, kMicFrameSamples);
    std::vector<int16_t> frame(kMicFrameSamples);
    for (int index = 0; index < frames; ++index) {
        std::fill(frame.begin(), frame.end(), 0);
        if (!audio.ReadAudioData(frame, kMicSampleRate, kMicFrameSamples)) {
            break;
        }
        if (index < warmup_frames) {
            continue;
        }
        probe.add_frame(frame.data(), static_cast<int>(frame.size()));
    }
    return probe.stats();
}

void PrintMicStats(const char* label, const ProbeStats& stats) {
    std::printf(
        "[audio] %s frames=%d dc=%.1f rms=%.1f rms_max=%.1f peak=%.1f "
        "mags50_100_500_623_831_1k_2k_4k=%.2f/%.2f/%.2f/%.2f/%.2f/%.2f/%.2f/%.2f\n",
        label, stats.frames, stats.dc, stats.rms, stats.rms_max, stats.peak, stats.band_mag(50),
        stats.band_mag(100), stats.band_mag(500), stats.band_mag(623), stats.band_mag(831),
        stats.band_mag(1000), stats.band_mag(2000), stats.band_mag(4000));
}

void ToneTask(void* arg) {
    auto* request = static_cast<ToneRequest*>(arg);
    AudioCodec* codec = request->codec;
    const int previous_volume = codec->output_volume();
    codec->SetOutputVolume(std::clamp(request->volume, 1, 100));
    codec->EnableOutput(true);

    std::vector<int16_t> chunk(kToneChunkSamples);
    SineTone tone(kSpeakerSampleRate, request->freq_hz, kToneAmplitude);
    const int frames = std::max(1, request->duration_ms / 10);
    for (int frame = 0; frame < frames; ++frame) {
        tone.fill(chunk.data(), kToneChunkSamples);
        codec->OutputData(chunk);
    }

    codec->SetOutputVolume(previous_volume);
    codec->EnableOutput(false);
    request->done.store(true);
    vTaskDelete(nullptr);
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
        InitHardware();
        stereo_queue_ = xQueueCreate(1, sizeof(XiaokouStereoFrame));
        if (stereo_queue_ == nullptr) {
            ReportInit("DOA queue", ESP_ERR_NO_MEM);
        }
        if (xTaskCreatePinnedToCore(&Task, "xk_sensors", 6144, this, 4, nullptr, 1) != pdPASS) {
            ESP_LOGE(kTag, "sensor task could not be created");
            return;
        }

        Register("radar", "dump | probe | track on|off", "LD2450 and eye/head tracking",
                 &RadarCommand);
        Register("imu", "dump | irq | sensitivity N | wake on|off | inject EVENT",
                 "BMI270 sample, INT1 and local reflex", &ImuCommand);
        Register("i2c", "scan", "Scan the prototype I2C bus", &I2cCommand);
        Register("sensors", "dump", "APDS-9960, AHT20 and touch readings", &SensorsCommand);
        Register("touch", "dump | calibrate", "Read or calibrate the three touch pads",
                 &TouchCommand);
        Register("led", "test [red|green|blue|white] | off", "Test the eight WS2812B pixels",
                 &LedCommand);
        Register("vibe", "test | off", "Test the vibration PWM output", &VibeCommand);
        Register("face", "dump | qr | still | live | full | pwm | <expression-id>",
                 "Vector eyes and QR preview", &FaceCommand);
        Register("audio",
                 "status | stop | doa | play [name] | mic [ms] | tone [Hz] [ms] [vol] | selftest",
                 "Inspect the audio path and verify speaker output with the microphones",
                 &AudioCommand);
    }

    void GlanceForApp(bool notification) {
        const int64_t until = esp_timer_get_time() + (notification ? 3'800'000 : 1'100'000);
        app_glance_.store(notification ? until : -until);
    }

    void SubmitStereo(const XiaokouStereoFrame& frame) {
        if (stereo_queue_ != nullptr) {
            xQueueOverwrite(stereo_queue_, &frame);
        }
    }

    void ClearDoa() {
        if (stereo_queue_ != nullptr) {
            xQueueReset(stereo_queue_);
        }
        clear_doa_.store(true);
    }

    /** @brief Latest applied expression snapshot (thread-safe). */
    FaceStatus CurrentFace() {
        const auto data = Snapshot();
        FaceStatus status{};
        status.expression = data.face_expression;
        std::snprintf(status.expression_id, sizeof(status.expression_id), "%s",
                      face::expression_id(data.face_expression));
        status.lid_tilt_deg = data.face_lid_tilt_deg;
        status.overlay = data.face_overlay;
        return status;
    }

    /** @brief Request a vector-face expression by ASCII id (consumed by PollLoop). */
    void RequestExpression(const char* expression_id, uint32_t manual_hold_ms = 0) {
        face::Expression expression{};
        if (!face::expression_from_id(expression_id, expression)) {
            ESP_LOGW(kTag, "face: unknown expression '%s'", expression_id);
            return;
        }
        if (manual_hold_ms > 0) {
            manual_face_until_us_.store(esp_timer_get_time() +
                                        static_cast<int64_t>(manual_hold_ms) * 1000);
        }
        face_request_.store(static_cast<int>(expression));
    }

    void ApplyBrainFace(face::Expression expr, bool has_overlay_override,
                        face::Overlay overlay_override, float overlay_level, float gaze_x,
                        float gaze_y, float audio_level, float breath_level, bool trigger_blink) {
        const std::lock_guard<std::mutex> lock(brain_out_mutex_);
        brain_face_.expression = expr;
        brain_face_.has_overlay_override = has_overlay_override;
        brain_face_.overlay_override = overlay_override;
        brain_face_.overlay_level = overlay_level;
        brain_face_.gaze_x = gaze_x;
        brain_face_.gaze_y = gaze_y;
        brain_face_.audio_level = audio_level;
        brain_face_.breath_level = breath_level;
        if (trigger_blink) {
            brain_face_.blink_pending = true;
        }
        brain_face_.dirty = true;
        brain_face_active_.store(true);
    }

    void ApplyBrainLed(const Rgb8* pixels, int count) {
        if (pixels == nullptr || count <= 0) {
            return;
        }
        const std::lock_guard<std::mutex> lock(brain_out_mutex_);
        const int n = std::min(count, kLedCount);
        bool changed = !brain_led_valid_;
        for (int i = 0; i < n; ++i) {
            const Rgb8 safe{
                static_cast<uint8_t>(std::min<uint8_t>(pixels[i].r, kMaxLedChannel)),
                static_cast<uint8_t>(std::min<uint8_t>(pixels[i].g, kMaxLedChannel)),
                static_cast<uint8_t>(std::min<uint8_t>(pixels[i].b, kMaxLedChannel)),
            };
            if (safe.r != brain_led_[i].r || safe.g != brain_led_[i].g ||
                safe.b != brain_led_[i].b) {
                changed = true;
            }
            brain_led_[i] = safe;
        }
        for (int i = n; i < kLedCount; ++i) {
            brain_led_[i] = Rgb8{0, 0, 0};
        }
        brain_led_valid_ = true;
        if (changed) {
            brain_led_dirty_ = true;
        }
    }

    void ApplyBrainVibe(float strength) {
        const float s = std::clamp(strength, 0.0f, 1.0f);
        const unsigned duty =
            (s <= 0.01f) ? 0u : static_cast<unsigned>(std::clamp(45.0f + s * 210.0f, 0.0f, 255.0f));
        const std::lock_guard<std::mutex> lock(brain_out_mutex_);
        if (duty != brain_vibe_duty_) {
            brain_vibe_duty_ = duty;
            brain_vibe_dirty_ = true;
        }
    }

    XiaokouSensorSummary GetSensorSummary() {
        const std::lock_guard<std::mutex> lock(readings_mutex_);
        XiaokouSensorSummary out{};
        out.radar_present = readings_.track.visible;
        if (out.radar_present) {
            const float x = readings_.track.position.x;
            const float y = readings_.track.position.y;
            out.radar_distance_m = std::sqrt(x * x + y * y);
        }
        out.aht_valid = readings_.aht.valid;
        out.temp_c = readings_.aht.temperature_c;
        out.rh_pct = readings_.aht.humidity_percent;
        out.light_valid = readings_.apds.light_valid;
        out.lux = readings_.apds.lux_estimate;
        return out;
    }

private:
    using Command = int (*)(void*, int, char**);

    void InitHardware() {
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

#if CONFIG_XIAOKOU_PROTO_LCD
        ReportInit("ST7789", XiaokouScreen::Instance().Start(i2c_bus_));
#endif
        ReportInit("WS2812B", InitStrip());
        const esp_err_t vibe_err = InitVibe();
        ReportInit("vibration", vibe_err);
        vibe_ready_ = vibe_err == ESP_OK;
        hardware_ready_.store(true);
    }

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

    bool IsManualFaceActive(int64_t now) const {
        return now < manual_face_until_us_.load() ||
               HeadSubsystem::Instance().IsManualOrSelftestActive();
    }

    void PollBrainFace() {
        if (!brain_face_active_.load()) {
            if (reflex_until_us_ != 0) {
                reflex_until_us_ = 0;
                face_.set_expression(face::Expression::Neutral);
            }
            return;
        }
        BrainFaceState output;
        {
            const std::lock_guard<std::mutex> lock(brain_out_mutex_);
            if (!brain_face_.dirty) {
                return;
            }
            output = brain_face_;
            brain_face_.blink_pending = false;
            brain_face_.dirty = false;
        }
        reflex_until_us_ = 0;
        face_.set_expression(output.expression);
        if (output.has_overlay_override) {
            face_.set_overlay_override(output.overlay_override, output.overlay_level);
        } else if (face_.has_overlay_override()) {
            face_.clear_overlay_override();
        }
        face_.set_gaze(output.gaze_x, output.gaze_y);
        face_.set_audio_level(output.audio_level);
        face_.set_breath_level(output.breath_level);
        if (output.blink_pending) {
            face_.force_blink();
        }
    }

    void PollLoop() {
        TickType_t tick = xTaskGetTickCount();
        int64_t previous = esp_timer_get_time();
        while (true) {
            const int64_t now = esp_timer_get_time();
            const auto now_ms = static_cast<uint32_t>(now / 1000);
            PollOutputs(now);
            PollTouch(now, now_ms);
            PollImu(now);
            const int queued_event = reflex_request_.exchange(-1);
            if (queued_event >= 0) {
                ApplyImuEvent({static_cast<ImuPosture>(queued_event), 1.0f, now}, true);
            }
            RadarFrame frame;
            PollRadarProbe(now);
            if (radar_bias_until_us_ == 0) {
                for (int budget = 8; budget > 0 && radar_.poll(frame); --budget) {
                    tracker_.update(frame, now_ms);
                }
            }
            const auto track = tracker_.track(now_ms);
            PublishRadarToBus(track, now, now_ms);

            const int64_t attention_us = esp_timer_get_time();
            const bool manual_face = IsManualFaceActive(attention_us);
            const int requested_expression = face_request_.exchange(-1);
            if (requested_expression >= 0) {
                const auto expression = static_cast<face::Expression>(requested_expression);
                face_.set_expression(expression);
                reflex_until_us_ = 0;
                face_.clear_overlay_override();
                ESP_LOGI(kTag, "face expression=%s", face::expression_id(expression));
            } else if (!manual_face && attention_us >= reflex_until_us_) {
                PollBrainFace();
            }
            PollAttention(track, static_cast<uint32_t>(attention_us / 1000), attention_us,
                          !manual_face);
            const auto glance = app_glance_.load();
            if (std::abs(glance) > attention_us && !manual_face) {
                face_.set_gaze(glance > 0 ? 0.65f : 0.0f, glance > 0 ? -0.80f : 0.20f);
                if (last_app_glance_ != glance && glance < 0) {
                    face_.force_blink();
                }
            }
            last_app_glance_ = glance;
            XiaokouScreen::Instance().Update(face_, (attention_us - previous) / 1'000'000.0f);
            previous = attention_us;

            GestureState gesture;
            if (apds_.poll(gesture) && gesture.direction != GestureDir::None) {
                ESP_LOGI(kTag, "APDS-9960 gesture %s", GestureName(gesture.direction));
                XiaokouEventBus().publish(
                    Event::gesture(gesture.direction, gesture.proximity, gesture.lux, now_ms));
                last_lux_pub_us_ = now;
            } else if (apds_.data().light_valid && (now - last_lux_pub_us_) >= 2'000'000) {
                last_lux_pub_us_ = now;
                XiaokouEventBus().publish(Event::gesture(GestureDir::None,
                                                         apds_.data().proximity / 255.0f,
                                                         apds_.data().lux_estimate, now_ms));
            }
            aht_.poll();
            PollI2cScan();
            PollDoa();

            {
                const std::lock_guard<std::mutex> lock(readings_mutex_);
                const auto& face_frame = face_.frame();
                readings_ = {radar_.report(),
                             track,
                             radar_.rx_bytes(),
                             radar_.framing_errors(),
                             radar_.received_us(),
                             face_frame.gaze_x,
                             face_frame.eyes[0].cx,
                             face_frame.eyes[1].cx,
                             apds_.data(),
                             aht_.data(),
                             touch_.data(),
                             face_frame.expression,
                             face_frame.eyes[0].lid_tilt_deg,
                             face_frame.overlay,
                             imu_.data(),
                             head_tracking_,
                             attention_.source,
                             attention_.eyes.yaw_deg,
                             knocks_,
                             blocked_knocks_,
                             doa_,
                             doa_us_,
                             doa_frames_,
                             doa_valid_};
            }
            // Avoid a burst of catch-up polls after sensor initialization or a CLI probe.
            if (xTaskGetTickCount() - tick > pdMS_TO_TICKS(20)) {
                tick = xTaskGetTickCount();
            }
            vTaskDelayUntil(&tick, pdMS_TO_TICKS(10));
        }
    }

    void PollTouch(int64_t now_us, uint32_t now_ms) {
        if (calibrate_.exchange(false)) {
            touch_.calibrate();
        }
        touch_.poll();
        TouchEvent event;
        while (touch_.poll_event(event)) {
            const char* name = kTouchNames[static_cast<int>(event.zone)];
            ESP_LOGI(kTag, "touch %s %s", name, event.action == TouchAction::Down ? "down" : "up");
            PublishTouchEdge(event, now_us, now_ms);
            if (event.action == TouchAction::Down) {
                constexpr face::Expression expressions[]{
                    face::Expression::Happy, face::Expression::Angry, face::Expression::Love};
                const auto expression = expressions[static_cast<int>(event.zone)];
                touch_until_us_ = esp_timer_get_time() + 280'000;
                ApplyReflex(expression,
                            event.zone == TouchZone::Back ? LedTest::Red : LedTest::Green);
                std::printf("[fusion] event=touch_%s source=touch latency_ms=%.1f face=%s\n", name,
                            (esp_timer_get_time() - event.occurred_us) / 1000.0,
                            face::expression_id(expression));
            }
        }
        PublishTouchStrokes(now_us, now_ms);
    }

    void PollImu(int64_t now) {
        const int sensitivity = tap_sensitivity_request_.exchange(-1);
        if (sensitivity >= 0) {
            tap_sensitivity_ = static_cast<uint8_t>(sensitivity);
            const esp_err_t err = imu_.set_tap_sensitivity(tap_sensitivity_);
            std::printf("[imu] sensitivity=%d result=%s\n", sensitivity, esp_err_to_name(err));
        }
        if (i2c_bus_ != nullptr && !imu_.data().online && now >= imu_retry_us_) {
            imu_retry_us_ = now + 3'000'000;
            const esp_err_t err = imu_.start(i2c_bus_, kImuInt, tap_sensitivity_);
            if (err == ESP_OK) {
                ESP_LOGI(kTag, "BMI270 Legacy addr=0x%02x INT1=GPIO%d", imu_.data().address,
                         kImuInt);
            } else if (err != ESP_ERR_NOT_FOUND) {
                ReportInit("BMI270", err);
            }
        }
        if (imu_probe_.exchange(false)) {
            uint32_t edges = 0;
            const esp_err_t err = imu_.probe_irq(edges);
            std::printf("[imu] irq_probe edges=%" PRIu32 " result=%s\n", edges,
                        esp_err_to_name(err));
        }
        imu_.update();
        ImuEvent event;
        while (imu_.poll_event(event)) {
            ApplyImuEvent(event, false);
        }
    }

    void ApplyReflex(face::Expression expression, LedTest color) {
        const int64_t now = esp_timer_get_time();
        if (!IsManualFaceActive(now)) {
            face_.set_expression(expression);
            face_.clear_overlay_override();
            reflex_until_us_ = now + 180'000;
        }
        if (strip_ != nullptr && now >= led_until_us_ && SetPixels(color) == ESP_OK) {
            led_until_us_ = now + 250'000;
        }
    }

    void ApplyImuEvent(const ImuEvent& event, bool injected) {
        const int64_t now = esp_timer_get_time();
        face::Expression expression;
        LedTest color;
        bool listen = false;
        switch (event.posture) {
            case ImuPosture::Knock:
                if (!injected) {
                    const bool cooldown = now < next_knock_us_;
                    const bool touch = now < touch_until_us_;
                    const bool vibration = vibe_active_ || now < vibe_quiet_until_us_;
                    if (cooldown || touch || vibration) {
                        ++blocked_knocks_;
                        std::printf("[imu] knock_suppressed cooldown=%d touch=%d vibration=%d\n",
                                    cooldown, touch, vibration);
                        return;
                    }
                    next_knock_us_ = now + kKnockCooldownUs;
                    ++knocks_;
                    const auto dev_state = Application::GetInstance().GetDeviceState();
                    const bool offline_local_state =
                        (dev_state == kDeviceStateIdle || dev_state == kDeviceStateStarting) &&
                        XiaokouBrainIsStarted() && !XiaokouBrainIsNetworkOnline();
                    listen = imu_wake_.load() &&
                             (dev_state == kDeviceStateIdle || offline_local_state);
                }
                attention_tracker_.knock(static_cast<uint32_t>(now / 1000));
                expression = face::Expression::Surprised;
                color = LedTest::Green;
                break;
            case ImuPosture::PickedUp:
                expression = face::Expression::Surprised;
                color = LedTest::Blue;
                break;
            case ImuPosture::Shaken:
                expression = face::Expression::Dizzy;
                color = LedTest::Blue;
                break;
            case ImuPosture::Fallen:
                expression = face::Expression::Confused;
                color = LedTest::Red;
                break;
            default:
                if (!injected) {
                    XiaokouEventBus().publish(Event::imu_posture(
                        event.posture, event.severity, static_cast<uint32_t>(now / 1000)));
                }
                return;
        }
        ApplyReflex(expression, color);
        if (!injected) {
            const auto now_ms = static_cast<uint32_t>(now / 1000);
            if (event.posture == ImuPosture::Knock) {
                const auto kind =
                    imu_.data().tap_count == 2 ? KnockKind::Double : KnockKind::Single;
                XiaokouEventBus().publish(Event::knock(kind, event.severity, now_ms, true));
            } else {
                XiaokouEventBus().publish(
                    Event::imu_posture(event.posture, event.severity, now_ms));
            }
        }
        std::printf("[fusion] event=%s source=%s knocks=%" PRIu32
                    " latency_ms=%.1f face=%s wake=%d\n",
                    sensors::imu_event_name(event.posture),
                    injected ? "cli" : (event.posture == ImuPosture::Knock ? "int1" : "imu"),
                    knocks_, (esp_timer_get_time() - event.occurred_us) / 1000.0,
                    face::expression_id(expression), listen);
        if (listen) {
            if (XiaokouBrainIsStarted() && !XiaokouBrainIsNetworkOnline()) {
                XiaokouEventBus().publish(Event::wake_word(WakeSource::Knock, "knock",
                                                           static_cast<uint32_t>(now / 1000)));
            } else {
                Application::GetInstance().StartListeningAutomatically();
            }
        }
    }

    void PollAttention(const sensors::RadarTrack& track, uint32_t now_ms, int64_t now,
                       bool apply_gaze) {
        const std::optional<float> radar =
            track.active ? std::optional{track.angle_deg} : std::nullopt;
        const std::optional<float> voice = doa_us_ != 0 && now - doa_us_ < kDoaHoldUs
                                               ? std::optional{doa_.angle_deg}
                                               : std::nullopt;
        attention_ = attention_tracker_.update(now_ms, radar, voice);
        const bool brain_allow = XiaokouBrainAllowAttentionTracking();
        const bool can_move = track_head_.load() && brain_allow && !XiaokouAppsDancing() &&
                              imu_.data().posture == ImuPosture::Flat;
        HeadSubsystem::Instance().UpdateTracking(can_move ? attention_.head : std::nullopt,
                                                 head_tracking_);
        const bool look = attention_.source != sensors::AttentionSource::None && brain_allow;
        if (!apply_gaze || (!look && brain_face_active_.load())) {
            return;
        }
        const float head_yaw = head_tracking_.online ? head_tracking_.yaw_deg : 0.0f;
        const float head_pitch = head_tracking_.online ? head_tracking_.pitch_deg : 0.0f;
        const float yaw = look ? attention_.eyes.yaw_deg - head_yaw : 0.0f;
        const float pitch = look ? attention_.eyes.pitch_deg - head_pitch : 0.0f;
        face_.set_gaze(std::clamp(yaw / 60.0f, -1.0f, 1.0f),
                       std::clamp(pitch / 35.0f, -1.0f, 1.0f));
    }

    void PollDoa() {
        if (clear_doa_.exchange(false)) {
            doa_us_ = doa_candidate_us_ = 0;
        }
        auto& frame = doa_pcm_;
        if (stereo_queue_ == nullptr || xQueueReceive(stereo_queue_, &frame, 0) != pdTRUE ||
            head_tracking_.moving || esp_timer_get_time() - frame.captured_us > kDoaHoldUs) {
            return;
        }
        ++doa_frames_;
        const auto estimate = doa_estimator_.estimate(frame.left.data(), frame.right.data());
        if (!estimate.valid || estimate.rms < 220.0f) {
            return;
        }
        ++doa_valid_;
        if (doa_candidate_us_ != 0 && frame.captured_us - doa_candidate_us_ < 230'000 &&
            std::abs(estimate.angle_deg - doa_candidate_deg_) <= 24.0f) {
            doa_us_ = frame.captured_us;
            doa_ = estimate;
        }
        doa_candidate_us_ = frame.captured_us;
        doa_candidate_deg_ = estimate.angle_deg;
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

    esp_err_t SetVibeDuty(unsigned duty, int64_t now) {
        auto err = ledc_set_duty(LEDC_LOW_SPEED_MODE, kVibeChannel, duty);
        if (err == ESP_OK) {
            err = ledc_update_duty(LEDC_LOW_SPEED_MODE, kVibeChannel);
        }
        if (err == ESP_OK) {
            if (vibe_active_ && duty == 0) {
                vibe_quiet_until_us_ = now + kVibeSettleUs;
            }
            vibe_active_ = duty != 0;
        }
        return err;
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
        } else if (led_until_us_ == 0 && strip_ != nullptr) {
            std::array<Rgb8, kLedCount> brain_pixels{};
            bool apply_led = false;
            {
                const std::lock_guard<std::mutex> lock(brain_out_mutex_);
                if (brain_led_dirty_) {
                    brain_pixels = brain_led_;
                    brain_led_dirty_ = false;
                    apply_led = true;
                }
            }
            if (apply_led) {
                for (int pixel = 0; pixel < kLedCount; ++pixel) {
                    const uint8_t r = std::min<uint8_t>(brain_pixels[pixel].r, kMaxLedChannel);
                    const uint8_t g = std::min<uint8_t>(brain_pixels[pixel].g, kMaxLedChannel);
                    const uint8_t b = std::min<uint8_t>(brain_pixels[pixel].b, kMaxLedChannel);
                    led_strip_set_pixel(strip_, pixel, r, g, b);
                }
                led_strip_refresh(strip_);
            }
        }

        auto vibe = vibe_request_.exchange(VibeTest::None);
        if (vibe == VibeTest::None && vibe_until_us_ != 0 && now >= vibe_until_us_) {
            vibe = VibeTest::Off;
        }
        if (vibe != VibeTest::None) {
            const unsigned duty = vibe == VibeTest::Pulse ? kVibeDuty : 0;
            const esp_err_t err = SetVibeDuty(duty, now);
            vibe_until_us_ = err == ESP_OK && duty != 0 ? now + kVibeTestUs : 0;
            if (duty == 0) {
                const std::lock_guard<std::mutex> lock(brain_out_mutex_);
                brain_vibe_dirty_ = brain_vibe_duty_ != 0;
            }
            ESP_LOGI(kTag, "vibe GPIO%d frequency=%" PRIu32 " duty=%u result=%s", kVibrationPwm,
                     ledc_get_freq(LEDC_LOW_SPEED_MODE, kVibeTimer), duty, esp_err_to_name(err));
        } else if (vibe_until_us_ == 0 && vibe_ready_) {
            unsigned brain_duty = 0;
            bool apply_vibe = false;
            {
                const std::lock_guard<std::mutex> lock(brain_out_mutex_);
                if (brain_vibe_dirty_) {
                    brain_duty = brain_vibe_duty_;
                    brain_vibe_dirty_ = false;
                    apply_vibe = true;
                }
            }
            if (apply_vibe) {
                SetVibeDuty(brain_duty, now);
            }
        }
    }

    void PublishRadarToBus(const sensors::RadarTrack& track, int64_t now_us, uint32_t now_ms) {
        const bool changed = (track.visible != last_radar_visible_);
        const bool moved = track.visible && (std::fabs(track.position.x - last_radar_x_) >= 0.04f ||
                                             std::fabs(track.position.y - last_radar_y_) >= 0.04f);
        const bool periodic = track.visible && (now_us - last_radar_pub_us_) >= 200'000;
        if (!changed && !moved && !periodic) {
            return;
        }
        const bool arrived = track.visible && !last_radar_visible_;
        last_radar_visible_ = track.visible;
        last_radar_x_ = track.position.x;
        last_radar_y_ = track.position.y;
        last_radar_pub_us_ = now_us;
        XiaokouEventBus().publish(Event::radar_presence(track.visible, track.position.x,
                                                        track.position.y, track.angle_deg,
                                                        track.gaze_x, arrived, now_ms, true));
    }

    void PublishTouchEdge(const TouchEvent& event, int64_t now_us, uint32_t now_ms) {
        const int idx = static_cast<int>(event.zone);
        if (idx < 0 || idx >= TouchPads::kCount) {
            return;
        }
        if (event.action == TouchAction::Down) {
            touch_down_us_[idx] = now_us;
            last_stroke_us_[idx] = now_us;
            uint8_t rapid = 1;
            if (event.zone == TouchZone::Back) {
                if ((now_us - back_tap_window_us_) > 2'500'000) {
                    back_tap_count_ = 0;
                }
                back_tap_count_ = static_cast<uint8_t>(std::min<unsigned>(back_tap_count_ + 1, 10));
                back_tap_window_us_ = now_us;
                rapid = back_tap_count_;
            }
            XiaokouEventBus().publish(
                Event::touch(event.zone, TouchAction::Down, 1.0f, rapid, now_ms));
        } else if (event.action == TouchAction::Up) {
            touch_down_us_[idx] = 0;
            XiaokouEventBus().publish(Event::touch(event.zone, TouchAction::Up, 0.0f, 1, now_ms));
        }
    }

    void PublishTouchStrokes(int64_t now_us, uint32_t now_ms) {
        const auto& pads = touch_.data();
        for (int i = 0; i < TouchPads::kCount; ++i) {
            if (pads[i].pressed && touch_down_us_[i] != 0 &&
                (now_us - touch_down_us_[i]) >= 350'000 &&
                (now_us - last_stroke_us_[i]) >= 450'000) {
                last_stroke_us_[i] = now_us;
                XiaokouEventBus().publish(Event::touch(
                    static_cast<TouchZone>(i), TouchAction::Stroke, pads[i].change, 1, now_ms));
            }
        }
    }

    Readings Snapshot() {
        const std::lock_guard<std::mutex> lock(readings_mutex_);
        return readings_;
    }

    static bool IsCommand(int argc, char** argv, const char* action) {
        return argc == 2 && std::strcmp(argv[1], action) == 0;
    }

    static bool SetSwitch(const char* arg, std::atomic<bool>& setting) {
        if (std::strcmp(arg, "on") == 0) {
            setting.store(true);
            return true;
        }
        if (std::strcmp(arg, "off") == 0) {
            setting.store(false);
            return true;
        }
        return false;
    }

    static int RadarCommand(void* context, int argc, char** argv) {
        auto& self = *static_cast<Peripherals*>(context);
        if (argc == 3 && std::strcmp(argv[1], "track") == 0 &&
            SetSwitch(argv[2], self.track_head_)) {
            std::printf("[radar] track=%d\n", self.track_head_.load());
            return 0;
        }
        if (IsCommand(argc, argv, "probe")) {
            if (!self.hardware_ready_.load() || !self.radar_ready_) {
                std::puts("[radar] UART unavailable");
                return 1;
            }
            self.radar_probe_.store(true);
            std::puts("[radar] probing UART2 RX");
            return 0;
        }
        if (!IsCommand(argc, argv, "dump")) {
            std::puts("usage: radar dump | probe | track on|off");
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
        const auto& head = data.head;
        std::printf(
            "[fusion] source=%s eye_yaw=%+.1f track=%d head_online=%d moving=%d "
            "head_yaw=%+.1f head_pitch=%+.1f target_yaw=%+.1f target_pitch=%+.1f "
            "moves=%" PRIu32 " eyes_ms=%" PRIu32 " head_ms=%" PRIu32 " lead_ms=%" PRIu32 "\n",
            AttentionName(data.attention_source), data.eye_yaw_deg, self.track_head_.load(),
            head.online, head.moving, head.yaw_deg, head.pitch_deg, head.target_yaw_deg,
            head.target_pitch_deg, head.moves, head.eyes_ms, head.move_ms,
            head.move_ms - head.eyes_ms);
        return 0;
    }

    static int ImuCommand(void* context, int argc, char** argv) {
        auto& self = *static_cast<Peripherals*>(context);
        if (IsCommand(argc, argv, "irq")) {
            self.imu_probe_.store(true);
            return 0;
        }
        if (argc == 3 && std::strcmp(argv[1], "sensitivity") == 0) {
            char* end = nullptr;
            const long sensitivity = std::strtol(argv[2], &end, 10);
            if (end != argv[2] && *end == '\0' && sensitivity >= 0 && sensitivity <= 15) {
                self.tap_sensitivity_request_.store(static_cast<int>(sensitivity));
                return 0;
            }
        }
        if (argc == 3 && std::strcmp(argv[1], "wake") == 0 && SetSwitch(argv[2], self.imu_wake_)) {
            std::printf("[imu] wake=%d\n", self.imu_wake_.load());
            return 0;
        }
        if (argc == 3 && std::strcmp(argv[1], "inject") == 0) {
            for (const auto event : {ImuPosture::Knock, ImuPosture::PickedUp, ImuPosture::Shaken,
                                     ImuPosture::Fallen}) {
                if (std::strcmp(argv[2], sensors::imu_event_name(event)) == 0) {
                    self.reflex_request_.store(static_cast<int>(event));
                    return 0;
                }
            }
        }
        if (!IsCommand(argc, argv, "dump")) {
            std::puts(
                "usage: imu dump | irq | sensitivity 0..15 | wake on|off | "
                "inject knock|picked_up|shaken|fallen");
            return 1;
        }
        const auto data = self.Snapshot();
        const auto& imu = data.imu;
        std::printf(
            "[imu] online=%d addr=0x%02x id=0x%02x init=0x%02x samples=%" PRIu32 " errors=%" PRIu32
            " gpio=%d edges=%" PRIu32 " motion_irqs=%" PRIu32 " tap_irqs=%" PRIu32
            " knocks=%" PRIu32 " suppressed=%" PRIu32
            " sensitivity=%u tap_count=%u posture=%s armed=%d wake=%d blocked_posture=%" PRIu32
            " blocked_filter=%" PRIu32 " blocked_motion=%" PRIu32 " impact_irqs=%" PRIu32
            " fifo_irqs=%" PRIu32 " fifo_samples=%" PRIu32 " fifo_pulses=%" PRIu32
            " fifo_overruns=%" PRIu32 " blocked_contact=%" PRIu32 "\n",
            imu.online, imu.address, imu.chip_id, imu.init_status, imu.samples, imu.errors, kImuInt,
            imu.irq_edges, imu.motion_irqs, imu.tap_irqs, data.knocks,
            data.blocked_knocks + imu.suppressed_taps + imu.moving_taps + imu.side_impact_taps,
            imu.tap_sensitivity, imu.tap_count, sensors::imu_event_name(imu.posture),
            imu.knock_armed, self.imu_wake_.load(), imu.suppressed_taps, data.blocked_knocks,
            imu.moving_taps, imu.impact_irqs, imu.fifo_irqs, imu.fifo_samples, imu.fifo_pulses,
            imu.fifo_overruns, imu.side_impact_taps);
        std::printf("[imu] sample_us=%" PRId64
                    " accel_g=(%+.3f,%+.3f,%+.3f) "
                    "gyro_dps=(%+.2f,%+.2f,%+.2f) int_level=%d\n",
                    imu.sampled_us, imu.accel_g.x, imu.accel_g.y, imu.accel_g.z, imu.gyro_dps.x,
                    imu.gyro_dps.y, imu.gyro_dps.z, gpio_get_level(kImuInt));
        return 0;
    }

    static int I2cCommand(void* context, int argc, char** argv) {
        if (!IsCommand(argc, argv, "scan")) {
            std::puts("usage: i2c scan");
            return 1;
        }
        auto& self = *static_cast<Peripherals*>(context);
        if (!self.hardware_ready_.load() || self.i2c_bus_ == nullptr) {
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
        if (!self.hardware_ready_.load() || self.strip_ == nullptr) {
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
        if (!self.hardware_ready_.load() || !self.vibe_ready_) {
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

    static int FaceCommand(void* context, int argc, char** argv) {
        auto& self = *static_cast<Peripherals*>(context);
        if (argc >= 2 && std::strcmp(argv[1], "dump") == 0) {
            XiaokouScreen::Instance().Diagnostics("dump");
            const FaceStatus status = self.CurrentFace();
            std::printf("[face] expression=%s name=%s lid_tilt=%.1fdeg overlay=%s\n",
                        status.expression_id, face::expression_name(status.expression),
                        status.lid_tilt_deg, face::overlay_id(status.overlay));
            return 0;
        }
        if (argc >= 2) {
            const std::string_view mode = argv[1];
            if (mode == "qr" || mode == "still" || mode == "live" || mode == "full" ||
                mode == "pwm") {
                XiaokouScreen::Instance().Diagnostics(mode);
                return 0;
            }
            face::Expression expression{};
            if (!face::expression_from_id(argv[1], expression)) {
                std::puts(
                    "usage: face dump | <neutral|happy|sad|angry|surprised|sleepy|dizzy|"
                    "love|thinking|listening|speaking|confused>");
                return 1;
            }
            self.RequestExpression(argv[1], 4000);
            std::printf("[face] request expression=%s\n", face::expression_id(expression));
            return 0;
        }
        std::puts("usage: face dump | <expression-id>");
        return 1;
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
        const ProbeStats baseline = CaptureMic(audio, kBaselineMs / 20, kMicWarmupFrames);
        PrintMicStats("baseline", baseline);

        // 阶段 1：走 AudioService 的本地提示音播放链路（解码→重采样→I2S→功放）。
        audio.PlaySound(Lang::Sounds::OGG_SUCCESS);
        const ProbeStats chime = CaptureMic(audio, kChimeMs / 20, 0);
        PrintMicStats("chime", chime);

        // 阶段 2：绕过解码，直接向 I2S 写正弦，用频率选择性做交叉验证。
        WaitPlaybackIdle(audio, 15000);
        ToneRequest* request = nullptr;
        if (StartTone(codec, freq_hz, kToneMs, volume, &request) != ESP_OK) {
            std::puts("[audio] tone task could not start");
            return 1;
        }
        const ProbeStats tone = CaptureMic(audio, kToneMs / 20, 2);
        WaitTone(request);
        PrintMicStats("tone", tone);

        const LoopbackVerdict verdict =
            xk::audio::evaluate_loopback(baseline, chime, tone, freq_hz);
        std::printf("[audio] chime_detected=%d tone_detected=%d snr_db=%.1f chime_mag=%.2f\n",
                    verdict.chime_detected, verdict.tone_detected, verdict.snr_db,
                    verdict.chime_mag);
        std::printf("[audio] selftest RESULT=%s snr_db=%.1f tone_mag=%.2f alt_mag=%.2f\n",
                    verdict.passed ? "PASS" : "FAIL", verdict.snr_db, verdict.tone_mag,
                    verdict.alt_mag);
        return verdict.passed ? 0 : 1;
    }

    static int AudioCommand(void* context, int argc, char** argv) {
        auto& self = *static_cast<Peripherals*>(context);
        AudioCodec* codec = Board::GetInstance().GetAudioCodec();
        if (codec == nullptr) {
            std::puts("[audio] codec unavailable");
            return 1;
        }
        if (IsCommand(argc, argv, "status")) {
            std::printf(
                "[audio] input=%dHz output=%dHz in_channels=%d volume=%d input_enabled=%d "
                "output_enabled=%d reset=%s state=%d\n",
                codec->input_sample_rate(), codec->output_sample_rate(), codec->input_channels(),
                codec->output_volume(), codec->input_enabled(), codec->output_enabled(),
                Board::ResetReasonName(esp_reset_reason()),
                static_cast<int>(Application::GetInstance().GetDeviceState()));
            return 0;
        }
        if (IsCommand(argc, argv, "stop")) {
            Application::GetInstance().StopListening();
            std::puts("[audio] stop requested");
            return 0;
        }
        if (IsCommand(argc, argv, "doa")) {
            const auto data = self.Snapshot();
            const int64_t age_ms =
                data.doa_us != 0 ? (esp_timer_get_time() - data.doa_us) / 1000 : -1;
            std::printf("[doa] valid=%d age_ms=%" PRId64
                        " angle=%+.1f delay=%+.2f confidence=%.2f "
                        "rms=%.1f frames=%" PRIu32 " valid_frames=%" PRIu32 "\n",
                        age_ms >= 0 && age_ms < kDoaHoldUs / 1000, age_ms, data.doa.angle_deg,
                        data.doa.delay_samples, data.doa.confidence, data.doa.rms, data.doa_frames,
                        data.doa_valid);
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
            const PauseIdleAudioInput pause(audio);
            const ProbeStats stats = CaptureMic(audio, duration_ms / 20, kMicWarmupFrames);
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
        if (argc >= 2 && std::strcmp(argv[1], "tone16") == 0) {
            const int freq_hz = argc >= 3 ? std::atoi(argv[2]) : kToneDefaultHz;
            const int duration_ms = argc >= 4 ? std::atoi(argv[3]) : kToneDefaultMs;
            const int volume = argc >= 5 ? std::atoi(argv[4]) : kToneDefaultVolume;
            if (freq_hz < 100 || freq_hz > 12000 || duration_ms < 100 || duration_ms > 5000 ||
                volume < 1 || volume > 100) {
                std::puts("usage: audio tone16 [100-12000 Hz] [100-5000 ms] [1-100 volume]");
                return 1;
            }
            QuiesceAudioPowerTimer(codec);
            const esp_err_t err = XiaokouAudioTone16Bit(freq_hz, duration_ms, volume);
            std::printf("[audio] tone16 %s freq_hz=%d duration_ms=%d volume=%d\n",
                        esp_err_to_name(err), freq_hz, duration_ms, volume);
            return err == ESP_OK ? 0 : 1;
        }
        if (argc >= 2 && std::strcmp(argv[1], "selftest") == 0) {
            const int freq_hz = argc >= 3 ? std::atoi(argv[2]) : kToneDefaultHz;
            const int volume = argc >= 4 ? std::atoi(argv[3]) : kToneDefaultVolume;
            const PauseIdleAudioInput pause(Application::GetInstance().GetAudioService());
            return RunAudioSelfTest(codec, freq_hz, volume);
        }
        std::puts(
            "usage: audio status | stop | doa | play [name] | mic [ms] | tone [Hz] [ms] [volume] | "
            "tone16 [Hz] [ms] [volume] | selftest [Hz] [volume]");
        return 1;
    }

    i2c_master_bus_handle_t i2c_bus_{};
    Ld2450 radar_{};
    Apds9960 apds_{};
    Aht20 aht_{};
    Bmi270 imu_{};
    TouchPads touch_{};
    sensors::RadarTracker tracker_{};
    sensors::AttentionTracker attention_tracker_{};
    sensors::Attention attention_{};
    HeadTrackingState head_tracking_{};
    face::FaceEngine face_{};
    std::atomic<int64_t> app_glance_{0};
    int64_t last_app_glance_{0};
    xk::audio::DoaEstimator doa_estimator_{};
    xk::audio::DoaEstimate doa_{};
    XiaokouStereoFrame doa_pcm_{};
    QueueHandle_t stereo_queue_{};
    float doa_candidate_deg_{};
    uint32_t doa_frames_{};
    uint32_t doa_valid_{};
    int64_t doa_candidate_us_{};
    int64_t doa_us_{};
    led_strip_handle_t strip_{};
    bool vibe_ready_{};
    bool vibe_active_{};
    bool radar_ready_{};
    int64_t led_until_us_{};
    int64_t vibe_until_us_{};
    int64_t vibe_quiet_until_us_{};
    int64_t imu_retry_us_{};
    int64_t reflex_until_us_{};
    int64_t next_knock_us_{};
    int64_t touch_until_us_{};
    uint32_t knocks_{};
    uint32_t blocked_knocks_{};
    uint8_t tap_sensitivity_{Bmi270::kDefaultTapSensitivity};
    std::atomic<LedTest> led_request_{LedTest::None};
    std::atomic<VibeTest> vibe_request_{VibeTest::None};
    std::atomic<bool> calibrate_{false};
    std::atomic<bool> radar_probe_{false};
    std::atomic<bool> i2c_scan_{false};
    std::atomic<bool> hardware_ready_{false};
    std::atomic<bool> imu_probe_{false};
    std::atomic<bool> imu_wake_{true};
    std::atomic<bool> track_head_{true};
    std::atomic<bool> clear_doa_{false};
    std::atomic<int> tap_sensitivity_request_{-1};
    std::atomic<int> reflex_request_{-1};
    std::atomic<int> face_request_{-1};
    int64_t radar_probe_until_us_{};
    int64_t radar_bias_until_us_{};
    unsigned scan_address_{};
    unsigned scan_found_{};
    std::mutex readings_mutex_;
    Readings readings_{};

    struct BrainFaceState {
        face::Expression expression{face::Expression::Neutral};
        bool has_overlay_override{false};
        face::Overlay overlay_override{face::Overlay::None};
        float overlay_level{0.0f};
        float gaze_x{0.0f};
        float gaze_y{0.0f};
        float audio_level{0.0f};
        float breath_level{0.0f};
        bool blink_pending{false};
        bool dirty{false};
    };

    std::mutex brain_out_mutex_;
    std::atomic<bool> brain_face_active_{false};
    std::atomic<int64_t> manual_face_until_us_{0};
    BrainFaceState brain_face_{};
    std::array<Rgb8, kLedCount> brain_led_{};
    bool brain_led_valid_{false};
    bool brain_led_dirty_{false};
    unsigned brain_vibe_duty_{0};
    bool brain_vibe_dirty_{false};

    bool last_radar_visible_{false};
    float last_radar_x_{0.0f};
    float last_radar_y_{0.0f};
    int64_t last_radar_pub_us_{0};
    int64_t last_lux_pub_us_{0};
    std::array<int64_t, TouchPads::kCount> touch_down_us_{};
    std::array<int64_t, TouchPads::kCount> last_stroke_us_{};
    int64_t back_tap_window_us_{0};
    uint8_t back_tap_count_{0};
};

Peripherals* g_peripherals = nullptr;

}  // namespace

void XiaokouSubmitStereo(const XiaokouStereoFrame& frame) {
    if (g_peripherals != nullptr) {
        g_peripherals->SubmitStereo(frame);
    }
}

void XiaokouClearDoa() {
    if (g_peripherals != nullptr) {
        g_peripherals->ClearDoa();
    }
}

void StartXiaokouPeripherals() {
    static Peripherals peripherals;
    g_peripherals = &peripherals;
    // Allocate sensor, RMT and SPI interrupts on CPU 1. CPU 0 must still
    // have interrupt slots for Wi-Fi, I2S and TLS after board construction.
    auto ready = xSemaphoreCreateBinary();
    if (!ready || xTaskCreatePinnedToCore(
                      [](void* arg) {
                          peripherals.Start();
                          xSemaphoreGive(static_cast<SemaphoreHandle_t>(arg));
                          vTaskDelete(nullptr);
                      },
                      "xk_init", 6144, ready, 4, nullptr, 1) != pdPASS) {
        ESP_LOGE(kTag, "peripheral init task unavailable");
    } else {
        xSemaphoreTake(ready, portMAX_DELAY);
    }
    if (ready)
        vSemaphoreDelete(ready);
}

void XiaokouGlanceForApp(bool notification) {
    if (g_peripherals) {
        g_peripherals->GlanceForApp(notification);
    }
}

void XiaokouRequestFaceExpression(const char* expression_id) {
    if (g_peripherals != nullptr && expression_id != nullptr) {
        g_peripherals->RequestExpression(expression_id);
    }
}

void XiaokouSetManualFaceExpression(const char* expression_id, uint32_t hold_ms) {
    if (g_peripherals != nullptr && expression_id != nullptr) {
        g_peripherals->RequestExpression(expression_id, hold_ms);
    }
}

void XiaokouApplyBrainFace(xk::face::Expression expr, bool has_overlay_override,
                           xk::face::Overlay overlay_override, float overlay_level, float gaze_x,
                           float gaze_y, float audio_level, float breath_level,
                           bool trigger_blink) {
    if (g_peripherals != nullptr) {
        g_peripherals->ApplyBrainFace(expr, has_overlay_override, overlay_override, overlay_level,
                                      gaze_x, gaze_y, audio_level, breath_level, trigger_blink);
    }
}

void XiaokouApplyBrainLed(const xk::hal::Rgb8* pixels, int count) {
    if (g_peripherals != nullptr) {
        g_peripherals->ApplyBrainLed(pixels, count);
    }
}

void XiaokouApplyBrainVibe(float strength) {
    if (g_peripherals != nullptr) {
        g_peripherals->ApplyBrainVibe(strength);
    }
}

bool XiaokouGetFaceExpression(char* out, size_t capacity) {
    if (g_peripherals == nullptr || out == nullptr || capacity == 0) {
        return false;
    }
    const FaceStatus status = g_peripherals->CurrentFace();
    std::snprintf(out, capacity, "%s", status.expression_id);
    return true;
}

void XiaokouGetSensorSummary(XiaokouSensorSummary& out) {
    if (g_peripherals == nullptr) {
        out = XiaokouSensorSummary{};
        return;
    }
    out = g_peripherals->GetSensorSummary();
}
