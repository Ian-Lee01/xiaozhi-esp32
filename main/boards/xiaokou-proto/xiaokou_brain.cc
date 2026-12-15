#include "xiaokou_brain.h"

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <mutex>

#include <esp_console.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "application.h"
#include "xiaokou_apps.h"
#include "xiaokou_core/brain/pet_brain.h"
#include "xiaokou_core/effects/led_effects.h"
#include "xiaokou_core/effects/sfx_synth.h"
#include "xiaokou_hal_esp/head_subsystem.h"
#include "xiaokou_hal_esp/nvs_storage.h"
#include "xiaokou_hal_esp/servo_subsystem.h"
#include "xiaokou_peripherals.h"

namespace {

constexpr char kTag[] = "XiaokouBrain";
constexpr uint32_t kTickPeriodMs = 50;  // 20 Hz，严格对齐 docs/03 §2.2

bool parse_float(const char* text, float& out) {
    if (text == nullptr || text[0] == '\0') {
        return false;
    }
    errno = 0;
    char* end = nullptr;
    const float value = std::strtof(text, &end);
    if (end == text || end == nullptr || *end != '\0' || errno == ERANGE || !std::isfinite(value)) {
        return false;
    }
    out = value;
    return true;
}

bool parse_u32(const char* text, uint32_t& out) {
    if (text == nullptr || text[0] == '\0') {
        return false;
    }
    errno = 0;
    char* end = nullptr;
    const unsigned long value = std::strtoul(text, &end, 10);
    if (end == text || end == nullptr || *end != '\0' || errno == ERANGE) {
        return false;
    }
    out = static_cast<uint32_t>(value);
    return true;
}

bool eq_icase(const char* a, const char* b) {
    if (a == nullptr || b == nullptr) {
        return false;
    }
    while (*a != '\0' && *b != '\0') {
        if (std::tolower(static_cast<unsigned char>(*a)) !=
            std::tolower(static_cast<unsigned char>(*b))) {
            return false;
        }
        ++a;
        ++b;
    }
    return *a == *b;
}

class BrainController {
public:
    xk::EventBus& bus() { return bus_; }

    void Start() {
        if (started_.load()) {
            return;
        }
        if (storage_.Open("xk_brain") != ESP_OK) {
            ESP_LOGW(kTag, "NVS xk_brain unavailable; affection persistence disabled");
        } else {
            brain_.attach_storage(&storage_);
        }
        brain_.attach_bus(&bus_);
        last_tick_us_ = esp_timer_get_time();

        RegisterCommands();

        if (xTaskCreatePinnedToCore(&BrainController::SfxTaskEntry, "xk_sfx", 4096, this, 3,
                                    &sfx_task_, 0) != pdPASS) {
            ESP_LOGW(kTag, "failed to create xk_sfx task");
        }
        if (xTaskCreatePinnedToCore(&BrainController::BrainTaskEntry, "xk_brain", 6144, this, 4,
                                    &brain_task_, 1) != pdPASS) {
            ESP_LOGE(kTag, "failed to create xk_brain task");
            return;
        }
        started_.store(true);
        ESP_LOGI(kTag, "started on Core 1 (20Hz), affection=%.1f",
                 brain_.emotion().mood().affection);
    }

    void QueueSfx(xk::effects::SfxId id, int volume_override = -1, uint32_t delay_ms = 0) {
        if (id == xk::effects::SfxId::None) {
            return;
        }
        pending_sfx_vol_.store(volume_override);
        pending_sfx_delay_ms_.store(std::min<uint32_t>(delay_ms, 2000u));
        pending_sfx_.store(static_cast<int>(id));
        if (sfx_task_ != nullptr) {
            xTaskNotifyGive(sfx_task_);
        }
    }

    bool IsStarted() const { return started_.load(); }
    bool IsQuietMode() const { return quiet_mode_.load(); }
    bool IsNetworkOnline() const { return network_online_.load(); }
    bool IsSleeping() const { return sleeping_.load(); }
    bool AllowAttentionTracking() const { return allow_attention_.load(); }

    void GetSummary(char* out, size_t capacity) {
        if (out == nullptr || capacity == 0) {
            return;
        }
        const std::lock_guard<std::mutex> lock(mutex_);
        const auto& o = brain_.output();
        std::snprintf(out, capacity,
                      "pet=%s sub=%s reflex=%s behavior=%s mood=%.2f "
                      "v=%.2f a=%.2f e=%.0f b=%.2f aff=%.1f quiet=%d online=%d",
                      xk::brain::pet_state_name(o.state), xk::brain::engaged_sub_name(o.engaged_sub),
                      xk::brain::reflex_kind_name(o.reflex),
                      xk::brain::BehaviorSelector::behavior_id(o.idle_behavior), o.mood_score,
                      o.mood.valence, o.mood.arousal, o.mood.energy, o.mood.boredom,
                      o.mood.affection, o.quiet_mode ? 1 : 0, o.network_online ? 1 : 0);
    }

    bool GetTelemetry(XiaokouBrainTelemetry& out) {
        if (!started_.load()) {
            return false;
        }
        const std::lock_guard<std::mutex> lock(mutex_);
        const auto& o = brain_.output();
        out.mood_score = o.mood_score;
        out.valence = o.mood.valence;
        out.arousal = o.mood.arousal;
        out.energy = o.mood.energy;
        out.boredom = o.mood.boredom;
        out.affection = o.mood.affection;
        out.quiet = o.quiet_mode;
        out.online = o.network_online;
        out.sleeping = sleeping_.load();
        out.started = true;
        return true;
    }

private:
    static void BrainTaskEntry(void* arg) { static_cast<BrainController*>(arg)->BrainLoop(); }
    static void SfxTaskEntry(void* arg) { static_cast<BrainController*>(arg)->SfxLoop(); }

    void SfxLoop() {
        for (;;) {
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(500));
            const int raw = pending_sfx_.exchange(-1);
            const int vol = pending_sfx_vol_.exchange(-1);
            const uint32_t delay_ms = pending_sfx_delay_ms_.exchange(0);
            if (raw <= 0 || raw >= static_cast<int>(xk::effects::SfxId::Count)) {
                continue;
            }
            if (delay_ms > 0) {
                vTaskDelay(pdMS_TO_TICKS(delay_ms));
            }
            const auto id = static_cast<xk::effects::SfxId>(raw);
            ESP_LOGI(kTag, "sfx play=%s vol=%d duration=%lums", xk::effects::sfx_id(id), vol,
                     static_cast<unsigned long>(xk::effects::sfx_duration_ms(id)));
            std::printf("[brain] sfx play=%s\n", xk::effects::sfx_id(id));
            std::fflush(stdout);
            XiaokouCodecPlaySfx(id, vol);
        }
    }

    void BrainLoop() {
        TickType_t last_wake = xTaskGetTickCount();
        for (;;) {
            const int64_t now_us = esp_timer_get_time();
            const float dt_s =
                std::clamp(static_cast<float>(now_us - last_tick_us_) / 1'000'000.0f, 0.005f, 0.25f);
            last_tick_us_ = now_us;
            const uint32_t now_ms = static_cast<uint32_t>(now_us / 1000);

            if (!paused_.load() && now_us >= paused_until_us_.load()) {
                xk::brain::BrainOutput out{};
                {
                    const std::lock_guard<std::mutex> lock(mutex_);
                    out = brain_.tick(dt_s, now_ms);
                }
                ApplyOutput(out);
            }
            vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(kTickPeriodMs));
        }
    }

    void ApplyOutput(const xk::brain::BrainOutput& out) {
        quiet_mode_.store(out.quiet_mode);
        network_online_.store(out.network_online);
        sleeping_.store(out.sleeping);
        allow_attention_.store(!out.sleeping && !out.quiet_mode &&
                               out.state != xk::brain::PetState::Reflex);

        auto& head = xk::hal::esp::HeadSubsystem::Instance();
        auto& servo = xk::hal::esp::ServoSubsystem::Instance();

        if (out.quiet_mode != last_quiet_) {
            last_quiet_ = out.quiet_mode;
            head.SetQuietMode(out.quiet_mode);
            servo.SetQuietMode(out.quiet_mode);
            if (out.quiet_mode) {
                XiaokouApplyBrainVibe(0.0f);
            }
            ESP_LOGI(kTag, "quiet_mode=%d state=%s", out.quiet_mode ? 1 : 0,
                     xk::brain::pet_state_name(out.state));
        }

        if (out.state != last_state_ || out.reflex != last_reflex_) {
            ESP_LOGI(kTag, "state=%s sub=%s reflex=%s expr=%s",
                     xk::brain::pet_state_name(out.state),
                     xk::brain::engaged_sub_name(out.engaged_sub),
                     xk::brain::reflex_kind_name(out.reflex),
                     xk::face::expression_id(out.expression));
            last_state_ = out.state;
            last_reflex_ = out.reflex;
        }

        if (out.cancel_action_seq != last_cancel_seq_) {
            last_cancel_seq_ = out.cancel_action_seq;
            head.StopAction();
        }

        const bool trigger_blink = (out.blink_seq != last_blink_seq_);
        last_blink_seq_ = out.blink_seq;
        const auto expression =
            XiaokouAppsFocusing() && out.expression == xk::face::Expression::Neutral
                ? xk::face::Expression::Thinking
                : out.expression;
        XiaokouApplyBrainFace(expression, out.has_overlay_override, out.overlay_override,
                              out.overlay_override_level, out.gaze_x, out.gaze_y, out.audio_level,
                              out.breath_level, trigger_blink);

        auto pixels = out.led_pixels;
        if (XiaokouAppsDnd()) {
            for (auto& pixel : pixels) {
                pixel = {static_cast<uint8_t>(pixel.r / 4), static_cast<uint8_t>(pixel.g / 4),
                         static_cast<uint8_t>(pixel.b / 4)};
            }
        }
        XiaokouApplyBrainLed(pixels.data(), static_cast<int>(pixels.size()));
        XiaokouApplyBrainVibe(out.quiet_mode ? 0.0f : out.vibe_strength);

        if (!out.quiet_mode && !out.head_grabbed && !XiaokouAppsDancing()) {
            if (out.action_seq != last_action_seq_) {
                last_action_seq_ = out.action_seq;
                head.StartActionFromBrain(out.action);
            } else if (out.head_move_seq != last_head_seq_) {
                last_head_seq_ = out.head_move_seq;
                head.MovePoseFromBrain(out.head_bus_pan_deg(), out.head_bus_tilt_deg(),
                                       out.head_duration_ms);
            }
        } else {
            last_action_seq_ = out.action_seq;
            last_head_seq_ = out.head_move_seq;
        }

        if (out.sfx_seq != last_sfx_seq_) {
            last_sfx_seq_ = out.sfx_seq;
            QueueSfx(out.sfx);
        }

        if (out.wake_listen_seq != last_wake_listen_seq_) {
            last_wake_listen_seq_ = out.wake_listen_seq;
            if (out.network_online) {
                auto& app = Application::GetInstance();
                if (app.GetDeviceState() == kDeviceStateIdle) {
                    app.WakeWordInvoke("knock");
                }
            }
        }
    }

    void RegisterCommands() {
        auto reg = [this](const char* name, const char* hint, const char* help,
                          int (*fn)(void*, int, char**)) {
            esp_console_cmd_t cmd{};
            cmd.command = name;
            cmd.hint = hint;
            cmd.help = help;
            cmd.func_w_context = fn;
            cmd.context = this;
            const esp_err_t err = esp_console_cmd_register(&cmd);
            if (err != ESP_OK) {
                ESP_LOGW(kTag, "register '%s' failed: %s", name, esp_err_to_name(err));
            }
        };
        reg("mood", "dump | set <dim> <val> | save | reset",
            "Inspect or adjust the 5D pet mood state (M5)", &BrainController::MoodCommand);
        reg("event", "<knock|touch|person|gesture|imu|grab|release|loud|voice|llm|wake|net> ...",
            "Inject synthetic events into xk::EventBus (M5)", &BrainController::EventCommand);
        reg("brain", "status | sleep | wake | quiet <on|off> | net <on|off> | sfx <id> | selftest",
            "Inspect pet brain state or run M5 self-test", &BrainController::BrainCommand);
    }

    static int MoodCommand(void* ctx, int argc, char** argv) {
        auto& self = *static_cast<BrainController*>(ctx);
        const char* sub = argc >= 2 ? argv[1] : "dump";
        if (std::strcmp(sub, "dump") == 0 || std::strcmp(sub, "status") == 0) {
            const std::lock_guard<std::mutex> lock(self.mutex_);
            const auto& m = self.brain_.emotion().mood();
            const float score = self.brain_.emotion().mood_score();
            std::printf(
                "[mood] valence=%+.3f arousal=%.3f energy=%.1f boredom=%.3f affection=%.1f "
                "score=%.3f suggested=%s\n",
                m.valence, m.arousal, m.energy, m.boredom, m.affection, score,
                xk::face::expression_id(
                    self.brain_.emotion().suggested_expression(self.brain_.output().sleeping)));
            std::fflush(stdout);
            return 0;
        }
        if (std::strcmp(sub, "set") == 0 && argc >= 4) {
            float val = 0.0f;
            if (!parse_float(argv[3], val)) {
                std::puts("[mood] invalid float value");
                return 1;
            }
            const std::lock_guard<std::mutex> lock(self.mutex_);
            auto m = self.brain_.emotion().mood();
            if (std::strcmp(argv[2], "valence") == 0) {
                m.valence = val;
            } else if (std::strcmp(argv[2], "arousal") == 0) {
                m.arousal = val;
            } else if (std::strcmp(argv[2], "energy") == 0) {
                m.energy = val;
            } else if (std::strcmp(argv[2], "boredom") == 0) {
                m.boredom = val;
            } else if (std::strcmp(argv[2], "affection") == 0) {
                m.affection = val;
            } else {
                std::puts("[mood] dim must be valence|arousal|energy|boredom|affection");
                return 1;
            }
            self.brain_.set_mood(m);
            const auto& clamped = self.brain_.emotion().mood();
            std::printf("[mood] set %s OK -> v=%+.3f a=%.3f e=%.1f b=%.3f aff=%.1f\n", argv[2],
                        clamped.valence, clamped.arousal, clamped.energy, clamped.boredom,
                        clamped.affection);
            std::fflush(stdout);
            return 0;
        }
        if (std::strcmp(sub, "save") == 0) {
            const std::lock_guard<std::mutex> lock(self.mutex_);
            const bool ok = self.brain_.save_mood();
            std::printf("[mood] save affection=%.1f %s\n",
                        self.brain_.emotion().mood().affection, ok ? "OK" : "FAIL");
            std::fflush(stdout);
            return ok ? 0 : 1;
        }
        if (std::strcmp(sub, "reset") == 0) {
            const std::lock_guard<std::mutex> lock(self.mutex_);
            self.brain_.emotion_mut().reset();
            std::puts("[mood] reset OK");
            std::fflush(stdout);
            return 0;
        }
        std::puts("usage: mood [dump | set <valence|arousal|energy|boredom|affection> <val> | save | reset]");
        return 1;
    }

    static int EventCommand(void* ctx, int argc, char** argv) {
        auto& self = *static_cast<BrainController*>(ctx);
        if (argc < 2) {
            std::puts(
                "usage: event <knock|touch|person|gesture|imu|grab|release|loud|voice|llm|wake|net|sleep|wake_cmd>");
            return 1;
        }
        const uint32_t now_ms = static_cast<uint32_t>(esp_timer_get_time() / 1000);
        const char* kind = argv[1];
        xk::Event ev{};
        bool valid = false;

        if (std::strcmp(kind, "knock") == 0) {
            const bool dbl = (argc >= 3 && std::strcmp(argv[2], "double") == 0);
            ev = xk::Event::knock(dbl ? xk::KnockKind::Double : xk::KnockKind::Single, 1.0f,
                                  now_ms);
            valid = true;
        } else if (std::strcmp(kind, "touch") == 0 && argc >= 3) {
            xk::hal::TouchZone zone = xk::hal::TouchZone::HeadTop;
            if (std::strcmp(argv[2], "head") == 0 || std::strcmp(argv[2], "head_top") == 0) {
                zone = xk::hal::TouchZone::HeadTop;
            } else if (std::strcmp(argv[2], "back") == 0) {
                zone = xk::hal::TouchZone::Back;
            } else if (std::strcmp(argv[2], "chin") == 0) {
                zone = xk::hal::TouchZone::Chin;
            } else {
                std::puts("[event] touch zone must be head|back|chin");
                return 1;
            }
            xk::hal::TouchAction action = xk::hal::TouchAction::Down;
            uint8_t rapid = 1;
            if (argc >= 4) {
                if (std::strcmp(argv[3], "up") == 0) {
                    action = xk::hal::TouchAction::Up;
                } else if (std::strcmp(argv[3], "stroke") == 0) {
                    action = xk::hal::TouchAction::Stroke;
                } else if (std::strcmp(argv[3], "poke") == 0) {
                    action = xk::hal::TouchAction::Down;
                    rapid = 2;
                }
            }
            ev = xk::Event::touch(zone, action, 1.0f, rapid, now_ms);
            valid = true;
        } else if (std::strcmp(kind, "person") == 0 && argc >= 3) {
            if (std::strcmp(argv[2], "none") == 0) {
                ev = xk::Event::radar_presence(false, 0.0f, 0.0f, 0.0f, 0.0f, false, now_ms);
                valid = true;
            } else if (argc >= 4) {
                float x = 0.0f;
                float y = 1.5f;
                if (parse_float(argv[2], x) && parse_float(argv[3], y)) {
                    const float angle = std::atan2(x, std::max(y, 0.15f)) * (180.0f / 3.14159265f);
                    const float gaze = std::clamp(angle / 45.0f, -1.0f, 1.0f);
                    const bool arrived = (argc >= 5 && std::strcmp(argv[4], "arrived") == 0);
                    ev = xk::Event::radar_presence(true, x, y, angle, gaze, arrived, now_ms);
                    valid = true;
                }
            }
        } else if (std::strcmp(kind, "gesture") == 0 && argc >= 3) {
            xk::hal::GestureDir dir = xk::hal::GestureDir::None;
            if (std::strcmp(argv[2], "left") == 0) dir = xk::hal::GestureDir::Left;
            else if (std::strcmp(argv[2], "right") == 0) dir = xk::hal::GestureDir::Right;
            else if (std::strcmp(argv[2], "up") == 0) dir = xk::hal::GestureDir::Up;
            else if (std::strcmp(argv[2], "down") == 0) dir = xk::hal::GestureDir::Down;
            else if (std::strcmp(argv[2], "near") == 0) dir = xk::hal::GestureDir::Near;
            else if (std::strcmp(argv[2], "far") == 0) dir = xk::hal::GestureDir::Far;
            float lux = 120.0f;
            if (argc >= 4) {
                parse_float(argv[3], lux);
            }
            if (dir != xk::hal::GestureDir::None) {
                ev = xk::Event::gesture(dir, dir == xk::hal::GestureDir::Near ? 0.9f : 0.2f, lux,
                                        now_ms);
                valid = true;
            }
        } else if (std::strcmp(kind, "imu") == 0 && argc >= 3) {
            xk::hal::ImuPosture p = xk::hal::ImuPosture::Flat;
            if (std::strcmp(argv[2], "flat") == 0) p = xk::hal::ImuPosture::Flat;
            else if (std::strcmp(argv[2], "picked_up") == 0) p = xk::hal::ImuPosture::PickedUp;
            else if (std::strcmp(argv[2], "shaken") == 0) p = xk::hal::ImuPosture::Shaken;
            else if (std::strcmp(argv[2], "fallen") == 0) p = xk::hal::ImuPosture::Fallen;
            else if (std::strcmp(argv[2], "tilted") == 0) p = xk::hal::ImuPosture::Tilted;
            ev = xk::Event::imu_posture(p, 1.0f, now_ms);
            valid = true;
        } else if (std::strcmp(kind, "grab") == 0) {
            ev = xk::Event::head_grab(true, 0.85f, now_ms);
            valid = true;
        } else if (std::strcmp(kind, "release") == 0) {
            ev = xk::Event::head_grab(false, 0.0f, now_ms);
            valid = true;
        } else if (std::strcmp(kind, "loud") == 0) {
            ev = xk::Event::loud_noise(1.0f, now_ms);
            valid = true;
        } else if (std::strcmp(kind, "voice") == 0 && argc >= 3) {
            xk::VoiceState vs = xk::VoiceState::Idle;
            if (std::strcmp(argv[2], "idle") == 0) vs = xk::VoiceState::Idle;
            else if (std::strcmp(argv[2], "connecting") == 0) vs = xk::VoiceState::Connecting;
            else if (std::strcmp(argv[2], "listening") == 0) vs = xk::VoiceState::Listening;
            else if (std::strcmp(argv[2], "thinking") == 0) vs = xk::VoiceState::Thinking;
            else if (std::strcmp(argv[2], "speaking") == 0) vs = xk::VoiceState::Speaking;
            else {
                std::puts("[event] voice must be idle|connecting|listening|thinking|speaking");
                return 1;
            }
            ev = xk::Event::voice_state(vs, now_ms);
            valid = true;
        } else if (std::strcmp(kind, "llm") == 0 && argc >= 3) {
            xk::face::Expression expr{};
            if (xk::llm_emotion_from_tag(argv[2], expr)) {
                ev = xk::Event::llm_emotion(expr, 1.0f, now_ms);
                valid = true;
            }
        } else if (std::strcmp(kind, "wake") == 0) {
            ev = xk::Event::wake_word(xk::WakeSource::Cli, "cli", now_ms);
            valid = true;
        } else if (std::strcmp(kind, "net") == 0 && argc >= 3) {
            const bool online = (std::strcmp(argv[2], "online") == 0 || std::strcmp(argv[2], "1") == 0);
            ev = xk::Event::network_state(online, now_ms);
            valid = true;
        } else if (std::strcmp(kind, "sleep") == 0) {
            ev = xk::Event::brain_command(xk::BrainCommandKind::Sleep,
                                          xk::face::Expression::Sleepy, "", now_ms);
            valid = true;
        } else if (std::strcmp(kind, "wake_cmd") == 0) {
            ev = xk::Event::brain_command(xk::BrainCommandKind::Wake,
                                          xk::face::Expression::Neutral, "", now_ms);
            valid = true;
        }

        if (!valid) {
            std::printf("[event] invalid arguments for '%s'\n", kind);
            return 1;
        }

        self.bus_.publish(ev);
        // 立刻推进一帧以便脚本紧接查询状态时可观测到确定性结果
        if (!self.paused_.load()) {
            xk::brain::BrainOutput out{};
            {
                const std::lock_guard<std::mutex> lock(self.mutex_);
                out = self.brain_.tick(0.02f, now_ms);
            }
            self.ApplyOutput(out);
        }
        std::printf("[event] published type=%s pending=%u\n", xk::event_type_name(ev.type),
                    static_cast<unsigned>(self.bus_.pending()));
        std::fflush(stdout);
        return 0;
    }

    static int BrainCommand(void* ctx, int argc, char** argv) {
        auto& self = *static_cast<BrainController*>(ctx);
        const char* sub = argc >= 2 ? argv[1] : "status";
        const uint32_t now_ms = static_cast<uint32_t>(esp_timer_get_time() / 1000);

        if (std::strcmp(sub, "status") == 0) {
            const std::lock_guard<std::mutex> lock(self.mutex_);
            const auto& o = self.brain_.output();
            uint8_t max_ch = 0;
            for (const auto& p : o.led_pixels) {
                max_ch = std::max({max_ch, p.r, p.g, p.b});
            }
            std::printf(
                "[brain] started=%d state=%s sub=%s reflex=%s behavior=%s expr=%s overlay=%s "
                "quiet=%d online=%d sleeping=%d person=%d vibe=%s(%.2f) led=%s(max=%u) sfx=%s\n",
                self.started_.load() ? 1 : 0, xk::brain::pet_state_name(o.state),
                xk::brain::engaged_sub_name(o.engaged_sub), xk::brain::reflex_kind_name(o.reflex),
                xk::brain::BehaviorSelector::behavior_id(o.idle_behavior),
                xk::face::expression_id(o.expression),
                xk::face::overlay_id(o.has_overlay_override
                                         ? o.overlay_override
                                         : xk::face::expression_preset(o.expression).overlay),
                o.quiet_mode ? 1 : 0, o.network_online ? 1 : 0, o.sleeping ? 1 : 0,
                o.person_present ? 1 : 0, xk::effects::vibe_pattern_id(o.vibe_pattern),
                o.vibe_strength, xk::effects::led_pattern_id(o.led_pattern), max_ch,
                xk::effects::sfx_id(o.sfx));
            std::printf(
                "[brain] mood v=%+.3f a=%.3f e=%.1f b=%.3f aff=%.1f score=%.3f "
                "gaze=(%+.2f,%+.2f) head_rel=(%+.1f,%+.1f) bus_pub=%lu drop=%lu\n",
                o.mood.valence, o.mood.arousal, o.mood.energy, o.mood.boredom, o.mood.affection,
                o.mood_score, o.gaze_x, o.gaze_y, o.head_pan_rel_deg, o.head_tilt_rel_deg,
                static_cast<unsigned long>(self.bus_.published_count()),
                static_cast<unsigned long>(self.bus_.dropped_count()));
            std::fflush(stdout);
            return 0;
        }
        if (std::strcmp(sub, "sleep") == 0) {
            self.bus_.publish(xk::Event::brain_command(xk::BrainCommandKind::Sleep,
                                                       xk::face::Expression::Sleepy, "", now_ms));
            std::puts("[brain] sleep queued");
            return 0;
        }
        if (std::strcmp(sub, "wake") == 0) {
            self.bus_.publish(xk::Event::brain_command(xk::BrainCommandKind::Wake,
                                                       xk::face::Expression::Neutral, "", now_ms));
            std::puts("[brain] wake queued");
            return 0;
        }
        if (std::strcmp(sub, "quiet") == 0 && argc >= 3) {
            const bool on = eq_icase(argv[2], "on") || std::strcmp(argv[2], "1") == 0;
            self.bus_.publish(xk::Event::voice_state(
                on ? xk::VoiceState::Listening : xk::VoiceState::Idle, now_ms));
            xk::brain::BrainOutput out{};
            {
                const std::lock_guard<std::mutex> lock(self.mutex_);
                out = self.brain_.tick(0.02f, now_ms);
            }
            self.ApplyOutput(out);
            std::printf("[brain] quiet_mode=%d OK\n", out.quiet_mode ? 1 : 0);
            std::fflush(stdout);
            return 0;
        }
        if (std::strcmp(sub, "net") == 0 && argc >= 3) {
            const bool online = eq_icase(argv[2], "online") || std::strcmp(argv[2], "1") == 0;
            self.bus_.publish(xk::Event::network_state(online, now_ms));
            xk::brain::BrainOutput out{};
            {
                const std::lock_guard<std::mutex> lock(self.mutex_);
                out = self.brain_.tick(0.02f, now_ms);
            }
            self.ApplyOutput(out);
            std::printf("[brain] network_online=%d OK\n", out.network_online ? 1 : 0);
            std::fflush(stdout);
            return 0;
        }
        if (std::strcmp(sub, "pause") == 0) {
            uint32_t ms = 10000;
            if (argc >= 3) {
                parse_u32(argv[2], ms);
            }
            self.paused_until_us_.store(esp_timer_get_time() + static_cast<int64_t>(ms) * 1000);
            std::printf("[brain] paused for %lums\n", static_cast<unsigned long>(ms));
            return 0;
        }
        if (std::strcmp(sub, "resume") == 0) {
            self.paused_.store(false);
            self.paused_until_us_.store(0);
            std::puts("[brain] resumed");
            return 0;
        }
        if (std::strcmp(sub, "sfx") == 0 && argc >= 3) {
            xk::effects::SfxId id = xk::effects::SfxId::None;
            if (!xk::effects::sfx_from_id(argv[2], id)) {
                std::puts(
                    "[brain] usage: brain sfx <offline_confused|wake_chirp|happy_chirp|"
                    "protest_beep|sleep_sigh> [vol] [delay_ms]");
                return 1;
            }
            int vol = -1;
            uint32_t delay_ms = 0;
            if (argc >= 4) {
                uint32_t parsed = 0;
                if (!parse_u32(argv[3], parsed) || parsed < 1 || parsed > 100) {
                    std::puts("[brain] sfx volume must be 1..100");
                    return 1;
                }
                vol = static_cast<int>(parsed);
            }
            if (argc >= 5) {
                if (!parse_u32(argv[4], delay_ms) || delay_ms > 2000) {
                    std::puts("[brain] sfx delay_ms must be 0..2000");
                    return 1;
                }
            }
            self.QueueSfx(id, vol, delay_ms);
            std::printf("[brain] sfx queued=%s vol=%d delay=%lu\n", xk::effects::sfx_id(id), vol,
                        static_cast<unsigned long>(delay_ms));
            return 0;
        }
        if (std::strcmp(sub, "selftest") == 0) {
            return self.RunSelftest();
        }
        std::puts(
            "usage: brain [status|sleep|wake|quiet <on|off>|net <online|offline>|pause [ms]|"
            "resume|sfx <id> [vol] [delay_ms]|selftest]");
        return 1;
    }

    int RunSelftest() {
        paused_.store(true);
        vTaskDelay(pdMS_TO_TICKS(60));

        int checks = 0;
        int passed = 0;
        auto check = [&](bool ok, const char* name, const char* detail = "") {
            ++checks;
            if (ok) {
                ++passed;
            }
            std::printf("[%s] %s%s%s\n", ok ? "PASS" : "FAIL", name,
                        detail[0] != '\0' ? "  " : "", detail);
        };

        // 1) EventBus 线程安全与回调重入 publish
        {
            auto test_bus = std::make_unique<xk::EventBus>();
            int seen = 0;
            test_bus->subscribe(xk::EventType::Knock, [&](const xk::Event&) {
                ++seen;
                test_bus->publish(xk::Event::loud_noise(0.5f, 1));
            });
            test_bus->subscribe(xk::EventType::LoudNoise, [&](const xk::Event&) { ++seen; });
            test_bus->publish(xk::Event::knock(xk::KnockKind::Single, 1.0f, 0));
            test_bus->dispatch();
            test_bus->dispatch();
            check(seen == 2, "event_bus_reentrant");
        }

        // 隔离测试大脑与真实 HAL 联动校验（堆分配避免 esp_console 栈帧过大）
        auto bus_ptr = std::make_unique<xk::EventBus>();
        auto brain_ptr = std::make_unique<xk::brain::PetBrain>();
        auto& bus = *bus_ptr;
        auto& test_brain = *brain_ptr;
        test_brain.attach_bus(&bus);
        uint32_t t_ms = 0;
        auto step = [&](float sec) {
            const int steps = std::max(1, static_cast<int>(sec / 0.05f + 0.5f));
            for (int i = 0; i < steps; ++i) {
                t_ms += 50;
                test_brain.tick(0.05f, t_ms);
            }
            return test_brain.output();
        };

        // 2) 摸头：效价/亲密度上升 + happy + blush + purr
        const float aff0 = test_brain.emotion().mood().affection;
        const float val0 = test_brain.emotion().mood().valence;
        bus.publish(xk::Event::touch(xk::hal::TouchZone::HeadTop, xk::hal::TouchAction::Down,
                                     1.0f, 1, t_ms));
        auto out = step(0.10f);
        check(out.expression == xk::face::Expression::Happy &&
                  out.led_pattern == xk::effects::LedPattern::Blush &&
                  out.vibe_pattern == xk::effects::VibePattern::Purr &&
                  out.mood.affection > aff0 && out.mood.valence > val0,
              "head_pet_blush_purr");

        // 3) 挠下巴：love + heart 图标
        bus.publish(
            xk::Event::touch(xk::hal::TouchZone::Chin, xk::hal::TouchAction::Down, 1.0f, 1, t_ms));
        out = step(0.10f);
        check(out.expression == xk::face::Expression::Love && out.has_overlay_override &&
                  out.overlay_override == xk::face::Overlay::Heart,
              "chin_scratch_love_heart");

        // 4) 连戳后背：angry 反射 + protest
        bus.publish(
            xk::Event::touch(xk::hal::TouchZone::Back, xk::hal::TouchAction::Down, 1.0f, 2, t_ms));
        out = step(0.10f);
        check(out.state == xk::brain::PetState::Reflex &&
                  out.reflex == xk::brain::ReflexKind::BackPoke &&
                  out.expression == xk::face::Expression::Angry &&
                  out.vibe_pattern == xk::effects::VibePattern::Protest,
              "back_poke_protest");
        step(2.2f);

        // 5) 睡眠 + 敲桌唤醒
        bus.publish(xk::Event::brain_command(xk::BrainCommandKind::Sleep,
                                             xk::face::Expression::Sleepy, "", t_ms));
        out = step(0.10f);
        const bool was_sleeping = out.sleeping && out.state == xk::brain::PetState::Sleeping;
        bus.publish(xk::Event::knock(xk::KnockKind::Single, 1.0f, t_ms));
        out = step(0.10f);
        check(was_sleeping && !out.sleeping && out.state == xk::brain::PetState::Idle,
              "sleep_knock_wake");

        // 6) 聆听安静模式：双臂断波 + 头部 quiet_mode + vibe=0
        auto& head = xk::hal::esp::HeadSubsystem::Instance();
        auto& servo = xk::hal::esp::ServoSubsystem::Instance();
        servo.Attach(xk::hal::ServoId::ArmLeft);
        bus.publish(xk::Event::voice_state(xk::VoiceState::Listening, t_ms));
        out = step(0.10f);
        head.SetQuietMode(out.quiet_mode);
        servo.SetQuietMode(out.quiet_mode);
        const auto left_snap = servo.Snapshot(xk::hal::ServoId::ArmLeft);
        const auto right_snap = servo.Snapshot(xk::hal::ServoId::ArmRight);
        const bool quiet_ok = out.quiet_mode && out.vibe_strength == 0.0f &&
                              head.quiet_mode() && servo.quiet_mode() &&
                              !left_snap.output_enabled && !right_snap.output_enabled;
        bus.publish(xk::Event::voice_state(xk::VoiceState::Idle, t_ms));
        out = step(0.10f);
        head.SetQuietMode(out.quiet_mode);
        servo.SetQuietMode(out.quiet_mode);
        check(quiet_ok && !out.quiet_mode, "listening_quiet_mode");

        // 7) 断网离线存活 + 困惑咿呀声 + 30% LED 硬限流 + 自动恢复 Idle
        bus.publish(xk::Event::network_state(false, t_ms));
        out = step(0.05f);
        bus.publish(xk::Event::wake_word(xk::WakeSource::Button, "boot_offline", t_ms));
        out = step(0.10f);
        uint8_t max_ch = 0;
        for (const auto& p : out.led_pixels) {
            max_ch = std::max({max_ch, p.r, p.g, p.b});
        }
        const bool offline_confused_ok =
            out.state == xk::brain::PetState::Reflex &&
            out.reflex == xk::brain::ReflexKind::OfflineConfused &&
            out.expression == xk::face::Expression::Confused && out.has_overlay_override &&
            out.overlay_override == xk::face::Overlay::Question &&
            out.led_pattern == xk::effects::LedPattern::Confused &&
            out.sfx == xk::effects::SfxId::OfflineConfused &&
            max_ch <= xk::effects::LedEffectEngine::kHardMaxChannel;
        out = step(2.8f);
        const bool recovered = (out.state == xk::brain::PetState::Idle);
        check(offline_confused_ok && recovered, "offline_confused_and_recover");

        // 8) NVS 亲密度持久化回读（写后还原）
        bool nvs_ok = false;
        if (storage_.ready()) {
            const float original_aff = brain_.emotion().mood().affection;
            auto writer = std::make_unique<xk::brain::EmotionEngine>();
            auto m = writer->mood();
            m.affection = 73.5f;
            writer->set_mood(m);
            const bool saved = writer->save(storage_);
            auto reader = std::make_unique<xk::brain::EmotionEngine>();
            const bool loaded = reader->load(storage_);
            nvs_ok = saved && loaded && std::fabs(reader->mood().affection - 73.5f) < 0.01f;
            // 恢复原有持久化值
            m.affection = original_aff;
            writer->set_mood(m);
            writer->save(storage_);
        }
        check(nvs_ok, "nvs_affection_persist");

        std::printf("[brain-selftest] RESULT=%s checks=%d/%d\n",
                    passed == checks ? "PASS" : "FAIL", passed, checks);
        std::fflush(stdout);

        paused_.store(false);
        return passed == checks ? 0 : 1;
    }

    xk::EventBus bus_{};
    xk::hal::esp::NvsStorage storage_{};
    xk::brain::PetBrain brain_{};
    std::mutex mutex_{};
    TaskHandle_t brain_task_{nullptr};
    TaskHandle_t sfx_task_{nullptr};
    std::atomic<bool> started_{false};
    std::atomic<bool> paused_{false};
    std::atomic<int64_t> paused_until_us_{0};
    std::atomic<bool> quiet_mode_{false};
    std::atomic<bool> network_online_{false};
    std::atomic<bool> sleeping_{false};
    std::atomic<bool> allow_attention_{true};
    std::atomic<int> pending_sfx_{-1};
    std::atomic<int> pending_sfx_vol_{-1};
    std::atomic<uint32_t> pending_sfx_delay_ms_{0};
    int64_t last_tick_us_{0};

    bool last_quiet_{false};
    xk::brain::PetState last_state_{xk::brain::PetState::Idle};
    xk::brain::ReflexKind last_reflex_{xk::brain::ReflexKind::None};
    uint32_t last_head_seq_{0};
    uint32_t last_action_seq_{0};
    uint32_t last_cancel_seq_{0};
    uint32_t last_blink_seq_{0};
    uint32_t last_sfx_seq_{0};
    uint32_t last_wake_listen_seq_{0};
};

BrainController& Controller() {
    static BrainController instance;
    return instance;
}

}  // namespace

xk::EventBus& XiaokouEventBus() { return Controller().bus(); }

void StartXiaokouBrain() { Controller().Start(); }

bool XiaokouBrainIsStarted() { return Controller().IsStarted(); }

bool XiaokouBrainIsQuietMode() { return Controller().IsQuietMode(); }

bool XiaokouBrainIsNetworkOnline() { return Controller().IsNetworkOnline(); }

bool XiaokouBrainIsSleeping() { return Controller().IsSleeping(); }

bool XiaokouBrainAllowAttentionTracking() { return Controller().AllowAttentionTracking(); }

void XiaokouBrainGetSummary(char* out, size_t capacity) { Controller().GetSummary(out, capacity); }

bool XiaokouBrainGetTelemetry(XiaokouBrainTelemetry& out) {
    return Controller().GetTelemetry(out);
}

void XiaokouQueueSfx(xk::effects::SfxId id, int volume_override) {
    Controller().QueueSfx(id, volume_override);
}
