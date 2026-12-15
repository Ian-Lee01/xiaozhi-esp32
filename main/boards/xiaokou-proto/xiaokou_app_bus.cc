#include "xiaokou_app_bus.h"

#include <algorithm>
#include <cstring>
#include <string_view>
#include <utility>

#include <esp_crt_bundle.h>
#include <esp_heap_caps.h>
#include <esp_log.h>

#include "system_info.h"

namespace xk::board {
namespace {

constexpr char kTag[] = "XkDeskBus";

bool valid_segment(std::string_view text) {
    return !text.empty() && text.size() <= 48 && std::all_of(text.begin(), text.end(), [](char ch) {
        return (ch >= 'a' && ch <= 'z') || (ch >= 'A' && ch <= 'Z') || (ch >= '0' && ch <= '9') ||
               ch == '-' || ch == '_';
    });
}

}  // namespace

void ExternalFree::operator()(uint8_t* memory) const { heap_caps_free(memory); }

DeskBus::DeskBus(TextSink text, VoiceSink voice)
    : text_(std::move(text)), voice_(std::move(voice)) {}

bool DeskBus::valid_config(const BusSettings& config) {
    const std::string_view uri(config.uri);
    return uri.substr(0, 8) == "mqtts://" && uri.size() > 8 && uri.size() <= 192 &&
           uri.substr(8).find_first_of("/?#@ \\") == std::string_view::npos &&
           uri.find_first_of("\r\n\t") == std::string_view::npos && valid_segment(config.pc_id) &&
           !config.username.empty() && config.username.size() <= 64 && !config.password.empty() &&
           config.password.size() <= 128 &&
           (config.ca_pem.empty() || (config.ca_pem.size() <= 3000 &&
                                      config.ca_pem.find("-----BEGIN CERTIFICATE-----") == 0));
}

bool DeskBus::start(BusSettings config) {
    if (client_) {
        return true;
    }
    if (!valid_config(config)) {
        return false;
    }
    config_ = std::move(config);
    const std::string prefix = "xiaokou/pc/" + config_.pc_id + "/";
    subscriptions_ = {prefix + "stats", prefix + "notify", prefix + "media", prefix + "voice",
                      "xiaokou/" + SystemInfo::GetMacAddress() + "/weather"};
    const std::string client_id = "xk-desk-" + SystemInfo::GetMacAddress();
    esp_mqtt_client_config_t mqtt{};
    mqtt.broker.address.uri = config_.uri.c_str();
    if (config_.ca_pem.empty()) {
        mqtt.broker.verification.crt_bundle_attach = esp_crt_bundle_attach;
    } else {
        mqtt.broker.verification.certificate = config_.ca_pem.c_str();
    }
    mqtt.credentials.client_id = client_id.c_str();
    mqtt.credentials.username = config_.username.c_str();
    mqtt.credentials.authentication.password = config_.password.c_str();
    mqtt.session.keepalive = 20;
    mqtt.network.reconnect_timeout_ms = 3000;
    mqtt.buffer.size = 2048;
    client_ = esp_mqtt_client_init(&mqtt);
    if (!client_) {
        return false;
    }
    if (esp_mqtt_client_register_event(client_, MQTT_EVENT_ANY, &event_handler, this) == ESP_OK &&
        esp_mqtt_client_start(client_) == ESP_OK) {
        return true;
    }
    esp_mqtt_client_destroy(client_);
    client_ = nullptr;
    return false;
}

void DeskBus::event_handler(void* instance, esp_event_base_t, int32_t type, void* data) {
    static_cast<DeskBus*>(instance)->on_event(type, static_cast<esp_mqtt_event_handle_t>(data));
}

void DeskBus::on_event(int32_t type, esp_mqtt_event_handle_t event) {
    switch (type) {
        case MQTT_EVENT_CONNECTED:
            for (size_t i = 0; i < subscriptions_.size(); ++i) {
                const int qos = i == 1 || i == 3 ? 0 : 1;
                if (esp_mqtt_client_subscribe_single(event->client, subscriptions_[i].c_str(),
                                                     qos) < 0) {
                    ESP_LOGW(kTag, "Desk subscription failed (%u)", static_cast<unsigned>(i));
                }
            }
            ESP_LOGI(kTag, "Desk MQTT connected");
            break;
        case MQTT_EVENT_DISCONNECTED:
            clear_packet();
            text_(DeskTopic::Stats, nullptr, 0, false);
            ESP_LOGI(kTag, "Desk MQTT disconnected");
            break;
        case MQTT_EVENT_DATA:
            receive(event);
            break;
        default:
            break;
    }
}

DeskTopic DeskBus::match_topic(const char* data, size_t size) const {
    const std::string_view topic(data, size);
    for (size_t i = 0; i < subscriptions_.size(); ++i) {
        if (topic == subscriptions_[i]) {
            return static_cast<DeskTopic>(i + 1);
        }
    }
    return DeskTopic::None;
}

void DeskBus::clear_packet() {
    packet_ = DeskTopic::None;
    received_ = expected_ = 0;
    voice_buffer_.reset();
}

void DeskBus::receive(esp_mqtt_event_handle_t event) {
    if (event->current_data_offset < 0 || event->data_len < 0 || event->total_data_len < 0) {
        clear_packet();
        return;
    }
    if (event->current_data_offset == 0) {
        clear_packet();
        if (!event->topic || event->topic_len <= 0) {
            return;
        }
        packet_ = match_topic(event->topic, event->topic_len);
        expected_ = static_cast<size_t>(event->total_data_len);
        retained_ = event->retain;
        if (packet_ == DeskTopic::Voice) {
            if (retained_ || expected_ <= kVoiceHeader || expected_ > kVoiceLimit) {
                clear_packet();
                return;
            }
            voice_buffer_.reset(static_cast<uint8_t*>(
                heap_caps_malloc(expected_, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT)));
            if (!voice_buffer_) {
                clear_packet();
                return;
            }
        } else if (expected_ >= text_buffer_.size() ||
                   (packet_ == DeskTopic::Notice && retained_)) {
            clear_packet();
            return;
        }
    }
    const size_t length = static_cast<size_t>(event->data_len);
    if (packet_ == DeskTopic::None ||
        static_cast<size_t>(event->current_data_offset) != received_ ||
        length > expected_ - received_ || (length > 0 && !event->data)) {
        clear_packet();
        return;
    }
    if (length > 0) {
        if (packet_ == DeskTopic::Voice) {
            std::memcpy(voice_buffer_.get() + received_, event->data, length);
        } else {
            std::memcpy(text_buffer_.data() + received_, event->data, length);
        }
    }
    received_ += length;
    if (received_ == expected_) {
        if (packet_ == DeskTopic::Voice) {
            voice_(std::move(voice_buffer_), received_);
        } else {
            text_buffer_[received_] = '\0';
            text_(packet_, text_buffer_.data(), received_, retained_);
        }
        clear_packet();
    }
}

}  // namespace xk::board
