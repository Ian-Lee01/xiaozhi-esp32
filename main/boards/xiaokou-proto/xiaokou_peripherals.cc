#include "xiaokou_peripherals.h"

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

#include <atomic>
#include <cinttypes>
#include <cstdio>
#include <cstring>
#include <mutex>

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
    face::Expression face_expression{face::Expression::Neutral};
    float face_lid_tilt_deg{0.0f};
};

struct FaceStatus {
    face::Expression expression{face::Expression::Neutral};
    char expression_id[16]{"neutral"};
    float lid_tilt_deg{0.0f};
    face::Overlay overlay{face::Overlay::None};
};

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
        Register("face", "dump | <expression-id>", "Vector face expression (M3-B)", &FaceCommand);
    }

    /** @brief Request a vector-face expression by ASCII id (consumed by PollLoop). */
    void RequestExpression(const char* expression_id) {
        face::Expression expression{};
        if (!face::expression_from_id(expression_id, expression)) {
            ESP_LOGW(kTag, "face: unknown expression '%s'", expression_id);
            return;
        }
        face_request_.store(static_cast<int>(expression));
    }

    /** @brief Latest applied expression snapshot (thread-safe). */
    FaceStatus CurrentFace() {
        const std::lock_guard<std::mutex> lock(readings_mutex_);
        FaceStatus status{};
        status.expression = face_expression_;
        std::snprintf(status.expression_id, sizeof(status.expression_id), "%s",
                      face_expression_id_);
        const auto& frame = face_.frame();
        status.lid_tilt_deg = frame.eyes[0].lid_tilt_deg;
        status.overlay = frame.overlay;
        return status;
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

            const int requested_expression = face_request_.exchange(-1);
            if (requested_expression >= 0) {
                const auto expression = static_cast<face::Expression>(requested_expression);
                face_.set_expression(expression);
                {
                    const std::lock_guard<std::mutex> lock(readings_mutex_);
                    face_expression_ = expression;
                    std::snprintf(face_expression_id_, sizeof(face_expression_id_), "%s",
                                  face::expression_id(expression));
                }
                ESP_LOGI(kTag, "face expression=%s", face::expression_id(expression));
            }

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
                             touch_.data(),         face_frame.expression,
                             face_frame.eyes[0].lid_tilt_deg};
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

    static int FaceCommand(void* context, int argc, char** argv) {
        auto& self = *static_cast<Peripherals*>(context);
        if (argc >= 2 && std::strcmp(argv[1], "dump") == 0) {
            const FaceStatus status = self.CurrentFace();
            std::printf("[face] expression=%s name=%s lid_tilt=%.1fdeg overlay=%s\n",
                        status.expression_id, face::expression_name(status.expression),
                        status.lid_tilt_deg, face::overlay_id(status.overlay));
            return 0;
        }
        if (argc >= 2) {
            face::Expression expression{};
            if (!face::expression_from_id(argv[1], expression)) {
                std::puts("usage: face dump | <neutral|happy|sad|angry|surprised|sleepy|dizzy|"
                          "love|thinking|listening|speaking|confused>");
                return 1;
            }
            self.RequestExpression(argv[1]);
            std::printf("[face] request expression=%s\n", face::expression_id(expression));
            return 0;
        }
        std::puts("usage: face dump | <expression-id>");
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
    std::atomic<int> face_request_{-1};
    face::Expression face_expression_{face::Expression::Neutral};
    char face_expression_id_[16]{"neutral"};
    int64_t radar_probe_until_us_{};
    int64_t radar_bias_until_us_{};
    unsigned scan_address_{};
    unsigned scan_found_{};
    std::mutex readings_mutex_;
    Readings readings_{};
};

Peripherals* g_peripherals = nullptr;

}  // namespace

void StartXiaokouPeripherals() {
    static Peripherals peripherals;
    g_peripherals = &peripherals;
    peripherals.Start();
}

void XiaokouRequestFaceExpression(const char* expression_id) {
    if (g_peripherals != nullptr && expression_id != nullptr) {
        g_peripherals->RequestExpression(expression_id);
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
