#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>

#include <mqtt_client.h>

namespace xk::board {

struct ExternalFree {
    void operator()(uint8_t* memory) const;
};
using ExternalBytes = std::unique_ptr<uint8_t[], ExternalFree>;

enum class DeskTopic : uint8_t { None, Stats, Notice, Media, Voice, Weather };

struct BusSettings {
    std::string uri;
    std::string pc_id;
    std::string username;
    std::string password;
    std::string ca_pem;
};

// Read-only subscription to the PC configured by the owner. Voice is binary
// G.711 μ-law, 8 kHz, preceded by "XKV1" and a 16-character notification ID.
class DeskBus {
public:
    using TextSink = std::function<void(DeskTopic, const char*, size_t, bool retained)>;
    using VoiceSink = std::function<void(ExternalBytes, size_t)>;
    DeskBus(TextSink text, VoiceSink voice);
    bool start(BusSettings config);
    static bool valid_config(const BusSettings& config);

    static constexpr size_t kVoiceHeader = 20;
    static constexpr size_t kVoiceLimit = kVoiceHeader + 8'000 * 6;

private:
    static void event_handler(void* instance, esp_event_base_t base, int32_t type, void* data);
    void on_event(int32_t type, esp_mqtt_event_handle_t event);
    void receive(esp_mqtt_event_handle_t event);
    void clear_packet();
    DeskTopic match_topic(const char* data, size_t size) const;

    BusSettings config_;
    std::array<std::string, 5> subscriptions_;
    TextSink text_;
    VoiceSink voice_;
    esp_mqtt_client_handle_t client_{nullptr};
    std::array<char, 1201> text_buffer_{};
    ExternalBytes voice_buffer_;
    DeskTopic packet_{DeskTopic::None};
    size_t received_{0};
    size_t expected_{0};
    bool retained_{false};
};

}  // namespace xk::board
