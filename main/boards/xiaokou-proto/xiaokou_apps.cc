#include "xiaokou_apps.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <memory>
#include <mutex>
#include <new>
#include <optional>
#include <string_view>
#include <utility>

#include <esp_console.h>
#include <esp_heap_caps.h>
#include <esp_log.h>
#include <esp_netif_sntp.h>
#include <esp_timer.h>
#include <cJSON.h>
#include <freertos/FreeRTOS.h>
#include <freertos/stream_buffer.h>
#include <freertos/task.h>
#include <mbedtls/base64.h>

#include "application.h"
#include "backlight.h"
#include "board.h"
#include "desk_view.h"
#include "mcp_server.h"
#include "settings.h"
#include "wifi_manager.h"
#include "xiaokou_app_bus.h"
#include "xiaokou_brain.h"
#include "xiaokou_hal_esp/head_subsystem.h"
#include "xiaokou_hal_esp/servo_subsystem.h"
#include "xiaokou_peripherals.h"

namespace {

using namespace xk::apps;
using xk::board::BusSettings;
using xk::board::DeskBus;
using xk::board::DeskTopic;
using xk::board::ExternalBytes;

constexpr const char* kTag = "XkApps";
constexpr const char* kSettings = "xk_apps";
constexpr const char* kBusSettings = "xk_desk_bus";
constexpr time_t kValidClock = 1'700'000'000;

extern const uint8_t kBreakStart[] asm("_binary_break_ulaw_start");
extern const uint8_t kBreakEnd[] asm("_binary_break_ulaw_end");
extern const uint8_t kStretchStart[] asm("_binary_stretch_ulaw_start");
extern const uint8_t kStretchEnd[] asm("_binary_stretch_ulaw_end");

uint64_t now_ms() { return static_cast<uint64_t>(esp_timer_get_time()) / 1000; }

std::string read_string(const cJSON* data, const char* key, size_t max_bytes) {
    const auto* field = cJSON_GetObjectItemCaseSensitive(data, key);
    if (!cJSON_IsString(field) || !field->valuestring ||
        std::strlen(field->valuestring) > max_bytes) {
        return {};
    }
    return field->valuestring;
}

double read_number(const cJSON* data, const char* key, double low, double high, double fallback) {
    const auto* field = cJSON_GetObjectItemCaseSensitive(data, key);
    if (!cJSON_IsNumber(field) || !std::isfinite(field->valuedouble) || field->valuedouble < low ||
        field->valuedouble > high) {
        return fallback;
    }
    return field->valuedouble;
}

bool valid_id(std::string_view id) {
    return id.size() == 16 && std::all_of(id.begin(), id.end(), [](char letter) {
               return (letter >= '0' && letter <= '9') || (letter >= 'a' && letter <= 'f');
           });
}

bool fresh_timestamp(const cJSON* data, bool retained, int64_t limit_seconds) {
    const auto now = std::time(nullptr);
    if (now < kValidClock) {
        return !retained;
    }
    return read_number(data, "ts", now - limit_seconds, now + 5, 0) > 0;
}

bool parse_integer(const char* text, int low, int high, int& value) {
    char* end = nullptr;
    const long number = std::strtol(text, &end, 10);
    if (end == text || *end != '\0' || number < low || number > high) {
        return false;
    }
    value = static_cast<int>(number);
    return true;
}

bool url_safe(char ch) {
    return (ch >= 'a' && ch <= 'z') || (ch >= 'A' && ch <= 'Z') ||
           (ch >= '0' && ch <= '9') || ch == '-' || ch == '_' || ch == '.' || ch == '~';
}

bool valid_catalog(std::string_view origin, std::string_view token) {
    return origin.starts_with("https://") && origin.size() > 8 && origin.size() <= 192 &&
           origin.substr(8).find_first_of("/?#@ \\\r\n\t") == std::string_view::npos &&
           token.size() >= 16 && token.size() <= 128 &&
           std::all_of(token.begin(), token.end(), url_safe);
}

std::string encode_query(std::string_view text) {
    constexpr char hex[] = "0123456789ABCDEF";
    std::string encoded;
    encoded.reserve(text.size() * 3);
    for (const unsigned char ch : text) {
        if (url_safe(ch)) {
            encoded.push_back(ch);
        } else {
            encoded.push_back('%');
            encoded.push_back(hex[ch >> 4]);
            encoded.push_back(hex[ch & 15]);
        }
    }
    return encoded;
}

struct CatalogTrack {
    std::string url;
    NotifyHttpsOptions https;
    uint64_t queued_ms;
    bool heard_reply;
};

enum class AudioSource : uint8_t { Off, Microphone, Playback };
enum class Prompt : uint8_t { None, Chime, Break, Stretch };

struct PlayedVoice {
    ExternalBytes bytes;
    size_t length{0};
    uint64_t until_ms{0};
};

class Controller {
public:
    Controller()
        : bus_(
              [this](DeskTopic topic, const char* json, size_t size, bool retained) {
                  receive_text(topic, json, size, retained);
              },
              [this](ExternalBytes bytes, size_t size) { receive_voice(std::move(bytes), size); }) {
    }

    void start();
    void network(bool online);
    void control(Control command);
    void swipe(int dx, int dy, int y, int height, int width);
    bool update_view(DeskView& view, bool visible, bool& banner);
    void pcm(const int16_t* samples, size_t count, AudioSource source);
    bool dancing() const { return dancing_.load(); }
    bool dnd() const { return dnd_.load(); }
    bool focusing() const { return focusing_.load(); }
    Page active() const { return page_.load(); }

private:
    bool local_time(std::tm& result) const;
    void publish_flags();
    void run();
    void tick();
    void apply_hardware();
    void process_music(AudioSource source, bool allow_dance);
    void dance(float direction);
    void receive_text(DeskTopic topic, const char* json, size_t size, bool retained);
    void receive_voice(ExternalBytes bytes, size_t size);
    void notify_worker();
    void run_voice();
    void register_mcp();
    void register_console();
    int console(int argc, char** argv);
    int configure_bus(int argc, char** argv);
    bool queue_catalog_track(std::string_view name);
    void play_queued_track(DeviceState state, uint64_t now);

    static constexpr size_t kStreamBytes = 8192;
    static constexpr int kTickMs = 25;
    std::mutex mutex_;
    AppManager apps_;
    Spectrum spectrum_{};
    DeskBus bus_;
    TaskHandle_t voice_task_{nullptr};
    MusicAnalyzer* analyzer_{nullptr};
    std::mutex stream_mutex_;
    StaticStreamBuffer_t stream_struct_{};
    StreamBufferHandle_t stream_{nullptr};
    ExternalBytes stream_storage_;
    std::atomic<AudioSource> source_{AudioSource::Off};
    std::atomic<Page> page_{Page::Face};
    std::atomic<bool> online_{false};
    std::atomic<bool> voice_playing_{false};
    std::atomic<bool> dancing_{false};
    std::atomic<bool> dnd_{false};
    std::atomic<bool> focusing_{false};
    uint32_t last_beat_{0};
    uint64_t motor_noise_until_ms_{0};
    std::atomic<unsigned> beat_moves_{0};
    unsigned notifications_{0};
    std::atomic<unsigned> spoken_notices_{0};
    int downlink_sum_{0};
    int downlink_count_{0};
    int tz_minutes_{480};
    int pending_volume_{-1};
    bool brightness_dirty_{false};
    bool last_night_{false};
    bool save_preferences_{false};
    bool network_initialized_{false};

    Prompt prompt_{Prompt::None};
    uint64_t prompt_until_ms_{0};
    PlayedVoice pending_voice_;
    std::string voice_id_;
    std::string ca_base64_;
    std::optional<CatalogTrack> queued_track_;
};

void Controller::start() {
    ::Settings preferences(kSettings);
    apps_.settings.manual_dnd = preferences.GetBool("dnd");
    apps_.settings.night_start =
        std::clamp<int>(preferences.GetInt("night_start", 23 * 60), 0, 1439);
    apps_.settings.night_end = std::clamp<int>(preferences.GetInt("night_end", 8 * 60), 0, 1439);
    apps_.settings.sedentary_minutes = std::clamp<int>(preferences.GetInt("sit_min", 45), 0, 240);
    tz_minutes_ = std::clamp<int>(preferences.GetInt("tz_min", 480), -720, 840);
    ::Settings display("display");
    apps_.settings.brightness = std::clamp<int>(display.GetInt("brightness", 100), 5, 100);
    ::Settings audio("audio");
    apps_.settings.volume = std::clamp<int>(audio.GetInt("output_volume", 30), 0, 100);

    void* storage = heap_caps_malloc(sizeof(MusicAnalyzer), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (storage) {
        analyzer_ = new (storage) MusicAnalyzer();
    }
    stream_storage_.reset(
        static_cast<uint8_t*>(heap_caps_malloc(kStreamBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT)));
    if (stream_storage_) {
        stream_ = xStreamBufferCreateStatic(kStreamBytes, sizeof(int16_t), stream_storage_.get(),
                                            &stream_struct_);
    }
    if (!analyzer_ || !stream_) {
        ESP_LOGW(kTag, "Music PCM buffer unavailable");
    }
    register_mcp();
    register_console();

    if (xTaskCreate([](void* self) { static_cast<Controller*>(self)->run_voice(); }, "xk_app_voice",
                    4096, this, 3, &voice_task_) != pdPASS) {
        ESP_LOGE(kTag, "Desk voice task unavailable");
    }
    if (xTaskCreatePinnedToCore([](void* self) { static_cast<Controller*>(self)->run(); },
                                "xk_apps", 6144, this, 3, nullptr, 1) != pdPASS) {
        ESP_LOGE(kTag, "Desk app task unavailable");
    }
}

void Controller::network(bool online) {
    online_.store(online);
    if (!online) {
        const std::lock_guard lock(mutex_);
        apps_.info.offline();
        pending_voice_ = {};
    }
}

void Controller::control(Control command) {
    const std::lock_guard lock(mutex_);
    apps_.apply(command, now_ms());
    switch (command) {
        case Control::VolumeDown:
        case Control::VolumeUp:
            pending_volume_ = apps_.settings.volume;
            break;
        case Control::BrightnessDown:
        case Control::BrightnessUp:
            brightness_dirty_ = true;
            break;
        case Control::Mute:
            XiaokouSetMicMuted(apps_.settings.mic_muted);
            break;
        case Control::Dnd:
            save_preferences_ = true;
            break;
        default:
            break;
    }
    publish_flags();
}

void Controller::swipe(int dx, int dy, int y, int height, int width) {
    const std::lock_guard lock(mutex_);
    apps_.swipe(dx, dy, y, height, width, now_ms());
    publish_flags();
}

bool Controller::update_view(DeskView& view, bool visible, bool& banner) {
    const std::lock_guard lock(mutex_);
    std::tm local{};
    const auto now = now_ms();
    banner = visible && !apps_.drawer() && apps_.banner_visible(now);
    return view.update(apps_, spectrum_, now, local_time(local) ? &local : nullptr, visible);
}

void Controller::pcm(const int16_t* samples, size_t count, AudioSource source) {
    if (source_.load(std::memory_order_relaxed) != source || !stream_ || !samples) {
        return;
    }
    const std::unique_lock lock(stream_mutex_, std::try_to_lock);
    if (!lock || source_.load(std::memory_order_relaxed) != source) {
        return;
    }
    if (source == AudioSource::Microphone) {
        const size_t bytes = count * sizeof(int16_t);
        if (xStreamBufferSpacesAvailable(stream_) >= bytes) {
            xStreamBufferSend(stream_, samples, bytes, 0);
        }
        return;
    }

    // AudioService has already decoded the PCM and resampled it to 48 kHz.
    // A box filter decimates it to the microphone's 16 kHz analysis rate.
    std::array<int16_t, 160> mono{};
    size_t written = 0;
    for (size_t i = 0; i < count; ++i) {
        downlink_sum_ += samples[i];
        if (++downlink_count_ == 3) {
            mono[written++] = static_cast<int16_t>(downlink_sum_ / 3);
            downlink_sum_ = downlink_count_ = 0;
        }
        if (written == mono.size() || (i == count - 1 && written > 0)) {
            const size_t bytes = written * sizeof(int16_t);
            if (xStreamBufferSpacesAvailable(stream_) >= bytes) {
                xStreamBufferSend(stream_, mono.data(), bytes, 0);
            }
            written = 0;
        }
    }
}

bool Controller::local_time(std::tm& result) const {
    const auto utc = std::time(nullptr);
    if (utc < kValidClock) {
        return false;
    }
    const time_t local = utc + tz_minutes_ * 60;
    return gmtime_r(&local, &result) != nullptr;
}

void Controller::publish_flags() {
    page_.store(apps_.active());
    dnd_.store(apps_.dnd());
    focusing_.store(apps_.pomodoro.phase() == Phase::Focus);
}

void Controller::run() {
    TickType_t wake = xTaskGetTickCount();
    while (true) {
        if (online_.load() && !network_initialized_) {
            const esp_sntp_config_t config = ESP_NETIF_SNTP_DEFAULT_CONFIG("pool.ntp.org");
            const esp_err_t clock = esp_netif_sntp_init(&config);
            if (clock != ESP_OK && clock != ESP_ERR_INVALID_STATE) {
                ESP_LOGW(kTag, "SNTP init failed: %s", esp_err_to_name(clock));
            }
            ::Settings stored(kBusSettings);
            BusSettings bus{stored.GetString("uri"), stored.GetString("pc"),
                            stored.GetString("user"), stored.GetString("pass"),
                            stored.GetString("ca")};
            if (!bus.uri.empty() && !bus_.start(std::move(bus))) {
                ESP_LOGW(kTag, "Desk broker could not start");
            }
            network_initialized_ = true;
        }
        tick();
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(kTickMs));
    }
}

void Controller::tick() {
    const auto now = now_ms();
    auto& app = Application::GetInstance();
    const auto state = app.GetDeviceState();
    const bool idle = state == kDeviceStateIdle;
    XiaokouSensorSummary sensors{};
    XiaokouGetSensorSummary(sensors);

    bool play_music = false;
    bool allow_dance = false;
    AppEffects effects{};
    {
        const std::lock_guard lock(mutex_);
        std::tm local{};
        const int minutes = local_time(local) ? local.tm_hour * 60 + local.tm_min : -1;
        effects = apps_.tick(now, minutes, sensors.radar_present, idle);
        publish_flags();
        play_music = apps_.active() == Page::Music && apps_.music.enabled;
        allow_dance = !apps_.dnd();
        if (effects.break_started || effects.sedentary_level == 3) {
            prompt_ = effects.break_started ? Prompt::Break : Prompt::Stretch;
            prompt_until_ms_ = now + 4500;
            notify_worker();
        }
    }

    apply_hardware();
    if (idle && (effects.break_started || effects.sedentary_level == 2)) {
        xk::hal::esp::HeadSubsystem::Instance().StartActionFromBrain(
            effects.break_started ? xk::motion::ActionId::Stretch : xk::motion::ActionId::Wave);
    } else if (idle && effects.sedentary_level == 1) {
        XiaokouGlanceForApp(false);
    }

    AudioSource source = AudioSource::Off;
    if (play_music && !XiaokouBrainIsQuietMode() && analyzer_ && stream_) {
        if (state == kDeviceStateSpeaking || state == kDeviceStateNotifying) {
            source = AudioSource::Playback;
        } else if (idle && !XiaokouMicMuted() &&
                   app.GetAudioService().IsPlaybackIdle() && !voice_playing_.load()) {
            source = AudioSource::Microphone;
        }
    }
    process_music(source, allow_dance);
    play_queued_track(state, now);
}

void Controller::apply_hardware() {
    // The board starts this worker before Application initializes its codec.
    const auto state = Application::GetInstance().GetDeviceState();
    if (state != kDeviceStateIdle && state != kDeviceStateSpeaking &&
        state != kDeviceStateListening && state != kDeviceStateNotifying &&
        state != kDeviceStateWifiConfiguring) {
        return;
    }
    auto& board = Board::GetInstance();
    auto* codec = board.GetAudioCodec();
    int brightness = -1, permanent_brightness = -1, volume = -1;
    bool saved = false, dnd = false;
    int night_start = 0, night_end = 0, sedentary = 0, tz = 0;
    {
        const std::lock_guard lock(mutex_);
        apps_.settings.mic_muted = XiaokouMicMuted();
        if (pending_volume_ >= 0) {
            volume = std::exchange(pending_volume_, -1);
        } else if (codec) {
            apps_.settings.volume = codec->output_volume();
        }
        const bool night = apps_.night();
        if (brightness_dirty_ || night != last_night_) {
            brightness =
                night ? std::min(15, apps_.settings.brightness) : apps_.settings.brightness;
            last_night_ = night;
            if (brightness_dirty_) {
                permanent_brightness = apps_.settings.brightness;
                brightness_dirty_ = false;
            }
        }
        if (save_preferences_) {
            saved = std::exchange(save_preferences_, false);
            night_start = apps_.settings.night_start;
            night_end = apps_.settings.night_end;
            sedentary = apps_.settings.sedentary_minutes;
            dnd = apps_.settings.manual_dnd;
            tz = tz_minutes_;
        }
    }
    if (permanent_brightness >= 0) {
        ::Settings display("display", true);
        display.SetInt("brightness", permanent_brightness);
    }
    if (brightness >= 0) {
        if (auto* backlight = board.GetBacklight()) {
            backlight->SetBrightness(brightness);
        }
    }
    if (volume >= 0 && codec) {
        codec->SetOutputVolume(volume);
    }
    if (saved) {
        ::Settings preferences(kSettings, true);
        preferences.SetInt("night_start", night_start);
        preferences.SetInt("night_end", night_end);
        preferences.SetInt("sit_min", sedentary);
        preferences.SetInt("tz_min", tz);
        preferences.SetBool("dnd", dnd);
    }
}

void Controller::process_music(AudioSource source, bool allow_dance) {
    if (!analyzer_ || !stream_) {
        return;
    }
    if (source != source_.load()) {
        {
            const std::lock_guard lock(stream_mutex_);
            xStreamBufferReset(stream_);
            downlink_sum_ = downlink_count_ = 0;
            source_.store(source);
        }
        analyzer_->reset();
        last_beat_ = 0;
    }
    if (source != AudioSource::Off) {
        std::array<int16_t, MusicAnalyzer::kHop> pcm{};
        for (int block = 0; block < 4; ++block) {
            const size_t bytes = xStreamBufferReceive(stream_, pcm.data(), sizeof(pcm), 0);
            if (!bytes) {
                break;
            }
            const bool accept_onsets = source != AudioSource::Microphone ||
                                       now_ms() >= motor_noise_until_ms_;
            analyzer_->push(pcm.data(), bytes / sizeof(int16_t), accept_onsets);
        }
    }
    const auto& spectrum = analyzer_->spectrum();
    const bool has_tempo = spectrum.active && spectrum.bpm > 0.0f;
    {
        const std::lock_guard lock(mutex_);
        spectrum_ = spectrum;
        apps_.music.has_tempo = has_tempo;
    }
    const bool should_dance = allow_dance && has_tempo && spectrum.beat_count > 0;
    const bool was_dancing = dancing_.exchange(should_dance);
    if (should_dance && last_beat_ != spectrum.beat_count) {
        dance((spectrum.beat_count & 1) ? 1.0f : -1.0f);
    } else if (was_dancing && !should_dance && !XiaokouBrainIsQuietMode()) {
        dance(0.0f);
    }
    last_beat_ = spectrum.beat_count;
}

void Controller::dance(float direction) {
    auto& head = xk::hal::esp::HeadSubsystem::Instance();
    auto& arms = xk::hal::esp::ServoSubsystem::Instance();
    if (head.MovePoseFromBrain(150.0f + 9.0f * direction, 150.0f + 3.0f * direction, 160)) {
        arms.MoveFromBrain(xk::hal::ServoId::ArmLeft, 90.0f + 14.0f * direction, 185);
        arms.MoveFromBrain(xk::hal::ServoId::ArmRight, 90.0f - 14.0f * direction, 185);
        // Mechanical noise remains visible in the spectrum but cannot become a new beat.
        motor_noise_until_ms_ = now_ms() + 250;
        if (direction != 0) {
            ++beat_moves_;
        }
    }
}

void Controller::receive_text(DeskTopic topic, const char* json, size_t size, bool retained) {
    if (size == 0) {
        const std::lock_guard lock(mutex_);
        if (topic == DeskTopic::Stats) {
            apps_.info.offline();
        } else if (topic == DeskTopic::Media) {
            apps_.info.media = {};
        } else if (topic == DeskTopic::Weather) {
            apps_.info.weather.reset();
        }
        return;
    }
    if (!json || std::memchr(json, '\0', size)) {
        return;
    }
    const std::unique_ptr<cJSON, decltype(&cJSON_Delete)> data(
        cJSON_ParseWithLengthOpts(json, size + 1, nullptr, true), &cJSON_Delete);
    if (!cJSON_IsObject(data.get())) {
        return;
    }
    const uint64_t now = now_ms();
    const std::lock_guard lock(mutex_);
    switch (topic) {
        case DeskTopic::Stats: {
            if (cJSON_IsFalse(cJSON_GetObjectItemCaseSensitive(data.get(), "online"))) {
                apps_.info.offline();
                break;
            }
            if (!fresh_timestamp(data.get(), retained, 10)) {
                break;
            }
            Stats stats{
                static_cast<float>(read_number(data.get(), "cpu_pct", 0, 100, -1)),
                static_cast<float>(read_number(data.get(), "mem_pct", 0, 100, -1)),
                static_cast<float>(read_number(data.get(), "gpu_pct", 0, 100, -1)),
                static_cast<float>(read_number(data.get(), "gpu_temp_c", 0, 150, -1)),
                static_cast<float>(read_number(data.get(), "net_up_kbps", 0, 100'000'000, -1)),
                static_cast<float>(read_number(data.get(), "net_down_kbps", 0, 100'000'000, -1)),
                static_cast<int64_t>(read_number(data.get(), "ts", 0, 4'102'444'800.0, 0)),
            };
            if (stats.cpu_pct >= 0 && stats.mem_pct >= 0) {
                const auto utc = std::time(nullptr);
                const int64_t age =
                    utc >= kValidClock ? std::max<int64_t>(0, utc - stats.timestamp) : 0;
                apps_.info.update_stats(stats, now, static_cast<uint64_t>(age) * 1000);
            }
            break;
        }
        case DeskTopic::Notice: {
            if (retained || !fresh_timestamp(data.get(), false, 15)) {
                break;
            }
            Notice notice{read_string(data.get(), "id", 16), read_string(data.get(), "app", 72),
                          read_string(data.get(), "title", 96),
                          read_string(data.get(), "body", 192)};
            if (!valid_id(notice.id)) {
                notice.id.clear();
            }
            const int count = static_cast<int>(read_number(data.get(), "count", 1, 32, 0));
            if (count) {
                notice.body = std::to_string(count) + " new notifications";
            }
            if (apps_.notify(std::move(notice), now)) {
                ++notifications_;
                XiaokouGlanceForApp(true);
                prompt_ = Prompt::Chime;
                prompt_until_ms_ = now + 1500;
                pending_voice_ = {};
                voice_id_.clear();
                notify_worker();
            }
            break;
        }
        case DeskTopic::Media: {
            Media media{read_string(data.get(), "title", 112),
                        read_string(data.get(), "artist", 112),
                        read_string(data.get(), "state", 16)};
            if (media.state == "closed") {
                apps_.info.media = {};
            } else if (media.state == "playing" || media.state == "paused" ||
                       media.state == "stopped") {
                apps_.info.media = std::move(media);
            }
            break;
        }
        case DeskTopic::Weather: {
            if (!fresh_timestamp(data.get(), retained, 3600)) {
                break;
            }
            Weather weather{read_string(data.get(), "city", 72),
                            read_string(data.get(), "summary", 72),
                            static_cast<float>(read_number(data.get(), "temp_c", -100, 80, -200))};
            if (!weather.city.empty() && !weather.summary.empty() && weather.temperature_c > -200) {
                apps_.info.weather = std::move(weather);
                apps_.info.weather_until_ms = now + 3'600'000;
            }
            break;
        }
        default:
            break;
    }
}

void Controller::receive_voice(ExternalBytes bytes, size_t size) {
    if (!bytes || size <= DeskBus::kVoiceHeader || std::memcmp(bytes.get(), "XKV1", 4) != 0) {
        return;
    }
    const std::string_view id(reinterpret_cast<const char*>(bytes.get() + 4), 16);
    const uint64_t now = now_ms();
    const std::lock_guard lock(mutex_);
    if (!apps_.banner_visible(now) || id != apps_.info.notice.id || id == voice_id_) {
        return;
    }
    voice_id_ = id;
    pending_voice_ = {std::move(bytes), size, now + 2500};
    notify_worker();
}

void Controller::notify_worker() {
    if (voice_task_) {
        xTaskNotifyGive(voice_task_);
    }
}

void Controller::run_voice() {
    uint64_t last_chime_ms = 0;
    while (true) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(180));
        const auto now = now_ms();
        if (Application::GetInstance().GetDeviceState() != kDeviceStateIdle ||
            !Application::GetInstance().GetAudioService().IsPlaybackIdle()) {
            continue;
        }
        Prompt prompt = Prompt::None;
        PlayedVoice voice{};
        {
            const std::lock_guard lock(mutex_);
            if (apps_.quiet_alerts()) {
                pending_voice_ = {};
                prompt_ = Prompt::None;
                continue;
            }
            if (prompt_until_ms_ <= now) {
                prompt_ = Prompt::None;
            }
            if (pending_voice_.until_ms <= now) {
                pending_voice_ = {};
            }
            prompt = std::exchange(prompt_, Prompt::None);
            voice = std::move(pending_voice_);
            pending_voice_ = {};
        }
        if (prompt == Prompt::None && !voice.bytes) {
            continue;
        }
        voice_playing_.store(true);
        if (prompt == Prompt::Chime && now - last_chime_ms >= 1200) {
            XiaokouCodecPlaySfx(xk::effects::SfxId::WakeChirp);
            last_chime_ms = now;
        } else if (prompt == Prompt::Break) {
            XiaokouCodecPlaySpeech(kBreakStart, kBreakEnd - kBreakStart, true);
        } else if (prompt == Prompt::Stretch) {
            XiaokouCodecPlaySpeech(kStretchStart, kStretchEnd - kStretchStart, true);
        }
        if (voice.bytes &&
            XiaokouCodecPlaySpeech(voice.bytes.get() + DeskBus::kVoiceHeader,
                                   voice.length - DeskBus::kVoiceHeader, false)) {
            ++spoken_notices_;
        }
        voice_playing_.store(false);
    }
}

bool Controller::queue_catalog_track(std::string_view name) {
    if (!online_.load() || name.size() > 128 ||
        name.find_first_of("\r\n\t") != std::string_view::npos) {
        return false;
    }
    ::Settings settings(kSettings);
    const auto value = settings.GetString("catalog");
    const auto split = value.find('\n');
    if (split == std::string::npos) {
        return false;
    }
    const std::string_view origin(value.data(), split);
    const std::string_view token(value.data() + split + 1, value.size() - split - 1);
    if (!valid_catalog(origin, token)) {
        return false;
    }
    ::Settings bus(kBusSettings);
    CatalogTrack song{std::string(origin) + "/track?name=" +
                          encode_query(name.empty() ? "random" : name),
                      {bus.GetString("ca"), std::string(token)}, now_ms(),
                      Application::GetInstance().GetDeviceState() == kDeviceStateSpeaking};
    const std::lock_guard lock(mutex_);
    queued_track_ = std::move(song);
    ESP_LOGI(kTag, "Catalog track queued");
    return true;
}

void Controller::play_queued_track(DeviceState state, uint64_t now) {
    auto& app = Application::GetInstance();
    std::optional<CatalogTrack> selected;
    bool finish_listening = false;
    {
        const std::lock_guard lock(mutex_);
        if (!queued_track_) {
            return;
        }
        if (!online_.load() || now - queued_track_->queued_ms >= 20'000) {
            queued_track_.reset();
            return;
        }
        if (state == kDeviceStateSpeaking) {
            queued_track_->heard_reply = true;
            return;
        }
        if (!app.GetAudioService().IsPlaybackIdle() || voice_playing_.load()) {
            return;
        }
        if (state == kDeviceStateIdle) {
            selected.swap(queued_track_);
            apps_.open(Page::Music, now);
            apps_.music.enabled = true;
            publish_flags();
        } else if (state == kDeviceStateListening) {
            // Let the spoken reply finish before taking over the shared decoder.
            finish_listening = queued_track_->heard_reply || now - queued_track_->queued_ms >= 5000;
        }
    }
    if (selected) {
        app.PlayRemoteMedia(std::move(selected->url), std::move(selected->https));
    } else if (finish_listening) {
        app.StopListening();
    }
}

void Controller::register_mcp() {
    auto& mcp = McpServer::GetInstance();
    mcp.AddTool(
        "self.app.open",
        "打开应用。可选 face 首页、pomodoro 番茄钟、info 电脑信息屏、music 听歌、settings 设置。",
        PropertyList({Property("name", kPropertyTypeString)}),
        [this](const PropertyList& properties) -> ReturnValue {
            const auto page = parse_page(properties["name"].value<std::string>());
            if (!page) {
                return false;
            }
            const std::lock_guard lock(mutex_);
            const bool opened = apps_.open(*page, now_ms());
            if (opened && *page == Page::Music) {
                apps_.music.enabled = true;
            }
            publish_flags();
            return opened;
        });
    mcp.AddTool("self.pomodoro.start", "启动番茄钟，默认专注25分钟，休息5分钟。",
                PropertyList({Property("minutes", kPropertyTypeInteger, 25, 1, 180),
                              Property("break_minutes", kPropertyTypeInteger, 5, 1, 60)}),
                [this](const PropertyList& args) -> ReturnValue {
                    const std::lock_guard lock(mutex_);
                    const auto now = now_ms();
                    const bool started = apps_.pomodoro.start(now, args["minutes"].value<int>(),
                                                              args["break_minutes"].value<int>());
                    if (started) {
                        apps_.open(Page::Pomodoro, now);
                        publish_flags();
                    }
                    return started;
                });
    mcp.AddTool("self.pomodoro.stop", "停止番茄钟。", PropertyList(),
                [this](const PropertyList&) -> ReturnValue {
                    const std::lock_guard lock(mutex_);
                    apps_.pomodoro.stop();
                    apps_.touch(now_ms());
                    publish_flags();
                    return true;
                });
    mcp.AddTool("self.pomodoro.status", "查询当前专注或休息剩余秒数。", PropertyList(),
                [this](const PropertyList&) -> ReturnValue {
                    const std::lock_guard lock(mutex_);
                    auto* result = cJSON_CreateObject();
                    const auto phase = apps_.pomodoro.phase();
                    cJSON_AddStringToObject(result, "phase",
                                            phase == Phase::Focus   ? "focus"
                                            : phase == Phase::Break ? "break"
                                                                    : "stopped");
                    cJSON_AddNumberToObject(result, "remaining_s",
                                            apps_.pomodoro.remaining_seconds(now_ms()));
                    return result;
                });
    mcp.AddTool("self.music.play",
                "用户要求播放歌曲、音乐或点歌时调用。按曲名播放 ECS 曲库中的音频并打开音乐频谱。"
                "未指定曲名时使用 random。",
                PropertyList({Property("name", kPropertyTypeString, std::string("random"))}),
                [this](const PropertyList& properties) -> ReturnValue {
                    if (queue_catalog_track(properties["name"].value<std::string>())) {
                        return std::string("曲库播放已排队，简短确认后设备会自动打开音乐页。");
                    }
                    return std::string("曲库未配置、设备未联网或曲名无效，当前无法播放。");
                });
    mcp.AddTool("self.pc.get_status",
                "查询 Windows 电脑真实 CPU / 内存 / GPU 温度和占用、网络速率。询问电脑 CPU "
                "多少时调用；online 为 false 表示暂无实时数据。",
                PropertyList(), [this](const PropertyList&) -> ReturnValue {
                    const std::lock_guard lock(mutex_);
                    auto* result = cJSON_CreateObject();
                    const bool online = apps_.info.fresh(now_ms());
                    cJSON_AddBoolToObject(result, "online", online);
                    if (online) {
                        const auto& stats = apps_.info.stats;
                        cJSON_AddNumberToObject(result, "cpu_pct", stats.cpu_pct);
                        cJSON_AddNumberToObject(result, "mem_pct", stats.mem_pct);
                        if (stats.gpu_pct >= 0)
                            cJSON_AddNumberToObject(result, "gpu_pct", stats.gpu_pct);
                        if (stats.gpu_temp_c >= 0)
                            cJSON_AddNumberToObject(result, "gpu_temp_c", stats.gpu_temp_c);
                        if (stats.net_up_kbps >= 0)
                            cJSON_AddNumberToObject(result, "net_up_kbps", stats.net_up_kbps);
                        if (stats.net_down_kbps >= 0)
                            cJSON_AddNumberToObject(result, "net_down_kbps", stats.net_down_kbps);
                        cJSON_AddNumberToObject(result, "ts", stats.timestamp);
                    }
                    return result;
                });
}

void Controller::register_console() {
    esp_console_cmd_t cmd{};
    cmd.command = "app";
    cmd.hint =
        "status | <page> | timer <focus> <break> | stop | night <start> <end> | "
        "sit <minutes> | tz <minutes> | bus <uri> <pc> <user> <pass> [private-ca] | bus ca-reset | "
        "bus ca-add <chunk> | catalog <https-origin> <token> | play [song] | "
        "listen [stop] | offline <seconds>";
    cmd.help = "Desk apps, TLS PC bus and bench diagnostics";
    cmd.func_w_context = [](void* self, int argc, char** argv) {
        return static_cast<Controller*>(self)->console(argc, argv);
    };
    cmd.context = this;
    if (esp_console_cmd_register(&cmd) != ESP_OK) {
        ESP_LOGW(kTag, "Desk console unavailable");
    }
}

int Controller::console(int argc, char** argv) {
    const std::string_view command = argc > 1 ? argv[1] : "status";
    if (command == "bus") {
        return configure_bus(argc, argv);
    }
    if (command == "catalog" && argc == 4) {
        if (!valid_catalog(argv[2], argv[3])) {
            std::puts("[app] Invalid HTTPS catalog settings.");
            return 1;
        }
        ::Settings settings(kSettings, true);
        settings.SetString("catalog", std::string(argv[2]) + "\n" + argv[3]);
        std::puts("[app] HTTPS catalog saved.");
        return 0;
    }
    if (command == "play" && argc <= 3) {
        return queue_catalog_track(argc == 3 ? argv[2] : "random") ? 0 : 1;
    }
    if (command == "listen") {
        auto& app = Application::GetInstance();
        if (argc == 2 && app.GetDeviceState() == kDeviceStateIdle) {
            app.StartListeningAutomatically();
            return 0;
        }
        if (argc == 3 && std::string_view(argv[2]) == "stop") {
            app.StopListening();
            return 0;
        }
        return 1;
    }
    if (command == "offline" && argc == 3) {
        auto& wifi = WifiManager::GetInstance();
        int seconds = 0;
        if (!parse_integer(argv[2], 5, 30, seconds) || !wifi.IsConnected() ||
            Application::GetInstance().GetDeviceState() != kDeviceStateIdle) {
            return 1;
        }
        static std::atomic<bool> running{false};
        if (running.exchange(true)) {
            return 1;
        }
        const auto ok = xTaskCreate(
            [](void* duration) {
                auto& manager = WifiManager::GetInstance();
                manager.StopStation();
                printf("[app] Wi-Fi stopped for the offline test\n");
                vTaskDelay(pdMS_TO_TICKS(reinterpret_cast<intptr_t>(duration) * 1000));
                manager.StartStation();
                running.store(false);
                vTaskDelete(nullptr);
            },
            "xk_offline", 4096, reinterpret_cast<void*>(static_cast<intptr_t>(seconds)),
            3, nullptr);
        if (ok != pdPASS) {
            running.store(false);
            return 1;
        }
        return 0;
    }
    const std::lock_guard lock(mutex_);
    const auto now = now_ms();
    if (command == "status" && argc <= 2) {
        const auto source = source_.load();
        const auto active_bands = std::count_if(spectrum_.bands.begin(), spectrum_.bands.end(),
                                                [](float level) { return level > 0.05f; });
        std::printf(
            "[app] page=%s dnd=%d night=%d remaining_s=%d PC=%s cpu=%.1f bpm=%.1f beat=%lu "
            "source=%s bands=%d beat_moves=%u notices=%u spoken=%u network=%d drawer=%d\n",
            page_id(apps_.active()), apps_.dnd(), apps_.night(),
            apps_.pomodoro.remaining_seconds(now), apps_.info.fresh(now) ? "online" : "offline",
            apps_.info.fresh(now) ? apps_.info.stats.cpu_pct : -1.0f, spectrum_.bpm,
            static_cast<unsigned long>(spectrum_.beat_count),
            source == AudioSource::Microphone ? "mic"
            : source == AudioSource::Playback ? "playback" : "off",
            static_cast<int>(active_bands), beat_moves_.load(), notifications_,
            spoken_notices_.load(), online_.load(), apps_.drawer());
        return 0;
    }
    if (const auto page = parse_page(command); page && argc == 2) {
        apps_.open(*page, now);
    } else if (command == "timer" && argc == 4) {
        int focus = 0, rest = 0;
        if (!parse_integer(argv[2], 1, 180, focus) || !parse_integer(argv[3], 1, 60, rest)) {
            return 1;
        }
        apps_.pomodoro.start(now, focus, rest);
        apps_.open(Page::Pomodoro, now);
    } else if (command == "stop" && argc == 2) {
        apps_.pomodoro.stop();
        apps_.touch(now);
    } else if (command == "night" && argc == 4) {
        int start = 0, end = 0;
        if (!parse_integer(argv[2], 0, 1439, start) || !parse_integer(argv[3], 0, 1439, end)) {
            return 1;
        }
        apps_.settings.night_start = start;
        apps_.settings.night_end = end;
        save_preferences_ = true;
    } else if (command == "sit" && argc == 3) {
        if (!parse_integer(argv[2], 0, 240, apps_.settings.sedentary_minutes)) {
            return 1;
        }
        save_preferences_ = true;
    } else if (command == "tz" && argc == 3) {
        if (!parse_integer(argv[2], -720, 840, tz_minutes_)) {
            return 1;
        }
        save_preferences_ = true;
    } else {
        std::puts("[app] Invalid command. See help app.");
        return 1;
    }
    publish_flags();
    return 0;
}

int Controller::configure_bus(int argc, char** argv) {
    if (argc == 3 && std::string_view(argv[2]) == "clear") {
        ::Settings store(kBusSettings, true);
        store.EraseAll();
        std::puts("[app] Desk MQTT cleared. Reboot to apply.");
        return 0;
    }
    if (argc == 3 && std::string_view(argv[2]) == "ca-reset") {
        ca_base64_.clear();
        return 0;
    }
    if (argc == 4 && std::string_view(argv[2]) == "ca-add") {
        const std::string_view chunk(argv[3]);
        if (chunk.empty() || ca_base64_.size() + chunk.size() > 4000 ||
            chunk.find_first_not_of(
                "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/=") !=
                std::string_view::npos) {
            return 1;
        }
        ca_base64_.append(chunk);
        return 0;
    }
    if (argc != 6 && (argc != 7 || std::string_view(argv[6]) != "private-ca")) {
        return 1;
    }
    BusSettings config{argv[2], argv[3], argv[4], argv[5], {}};
    if (argc == 7) {
        config.ca_pem.resize(3000);
        size_t decoded = 0;
        if (ca_base64_.empty() ||
            mbedtls_base64_decode(reinterpret_cast<unsigned char*>(config.ca_pem.data()),
                                  config.ca_pem.size(), &decoded,
                                  reinterpret_cast<const unsigned char*>(ca_base64_.data()),
                                  ca_base64_.size()) != 0) {
            return 1;
        }
        config.ca_pem.resize(decoded);
    }
    if (!DeskBus::valid_config(config)) {
        std::puts("[app] Invalid TLS broker settings.");
        return 1;
    }
    ::Settings store(kBusSettings, true);
    store.SetString("uri", config.uri);
    store.SetString("pc", config.pc_id);
    store.SetString("user", config.username);
    store.SetString("pass", config.password);
    store.SetString("ca", config.ca_pem);
    ca_base64_.clear();
    std::puts("[app] Desk MQTT saved. Reboot to apply.");
    return 0;
}

Controller& desk() {
    static Controller controller;
    return controller;
}

}  // namespace

void StartXiaokouApps() { desk().start(); }
void XiaokouAppsNetwork(bool online) { desk().network(online); }
void XiaokouAppsControl(Control control) { desk().control(control); }
void XiaokouAppsSwipe(int dx, int dy, int y, int height, int width) {
    desk().swipe(dx, dy, y, height, width);
}
bool XiaokouAppsUpdateView(DeskView& view, bool visible, bool& banner) {
    return desk().update_view(view, visible, banner);
}
bool XiaokouAppsShowFace() { return desk().active() == Page::Face; }
void XiaokouAppsPcm(const int16_t* samples, size_t count, bool playback) {
    desk().pcm(samples, count, playback ? AudioSource::Playback : AudioSource::Microphone);
}
bool XiaokouAppsDancing() { return desk().dancing(); }
bool XiaokouAppsDnd() { return desk().dnd(); }
bool XiaokouAppsFocusing() { return desk().focusing(); }
const char* XiaokouAppsActiveId() { return page_id(desk().active()); }
