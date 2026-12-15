// M7：小叩总线 MQTTS 设备端客户端（esp-mqtt + 私有 CA）。
#include "xiaokou_device_bus.h"

#include <atomic>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <string>

#include <cJSON.h>
#include <esp_console.h>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <mqtt_client.h>

#include "application.h"
#include "board.h"
#include "display.h"
#include "settings.h"
#include "system_info.h"
#include "xiaokou_brain.h"
#include "xiaokou_bus_ca.h"
#include "xiaokou_peripherals.h"

namespace {

constexpr char kTag[] = "XkDeviceBus";
constexpr char kNvsNamespace[] = "xk_bus";
constexpr int kPublishPeriodMs = 10000;

std::atomic<bool> g_connected{false};
std::atomic<bool> g_task_started{false};
std::atomic<esp_mqtt_client_handle_t> g_client{nullptr};
std::string g_uri;
std::string g_username;
std::string g_password;
std::string g_device_id;
std::string g_state_topic;
std::string g_cmd_topic;

bool ValidSegment(const std::string& value, size_t limit, bool allow_colon_space = false) {
    if (value.empty() || value.size() > limit) {
        return false;
    }
    for (char ch : value) {
        if (ch < 0x20 || ch == 0x7f) {
            return false;
        }
        if (!allow_colon_space && (ch == ' ' || ch == '\t')) {
            return false;
        }
    }
    return true;
}

std::string SanitizeAscii(const char* text, size_t limit) {
    std::string out;
    if (text == nullptr) {
        return out;
    }
    for (size_t i = 0; text[i] != '\0' && out.size() < limit; ++i) {
        const char ch = text[i];
        if ((ch >= 'a' && ch <= 'z') || (ch >= 'A' && ch <= 'Z') || (ch >= '0' && ch <= '9') ||
            ch == '_' || ch == '-' || ch == ' ') {
            out.push_back(ch);
        }
    }
    return out;
}

void AppendNumber(std::string& out, const char* format, double value) {
    char buffer[64];
    std::snprintf(buffer, sizeof(buffer), format, value);
    out += buffer;
}

void PublishState() {
    auto* client = g_client.load();
    if (client == nullptr || !g_connected.load() || g_state_topic.empty()) {
        return;
    }

    XiaokouBrainTelemetry brain{};
    const bool has_brain = XiaokouBrainGetTelemetry(brain);
    XiaokouSensorSummary sensors{};
    XiaokouGetSensorSummary(sensors);
    char face[24] = {"neutral"};
    if (!XiaokouGetFaceExpression(face, sizeof(face))) {
        std::strcpy(face, "neutral");
    }
    const std::string expression = SanitizeAscii(face, 20);
    const bool presence = sensors.radar_present && sensors.radar_distance_m > 0.02f &&
                          sensors.radar_distance_m < 12.0f;
    const time_t now = std::time(nullptr);
    const long long ts = now > 1600000000 ? static_cast<long long>(now) : 0LL;

    std::string payload = "{";
    AppendNumber(payload, "\"mood\":%.2f", brain.mood_score);
    AppendNumber(payload, ",\"valence\":%.2f", brain.valence);
    AppendNumber(payload, ",\"arousal\":%.2f", brain.arousal);
    AppendNumber(payload, ",\"energy\":%.0f", brain.energy);
    AppendNumber(payload, ",\"boredom\":%.2f", brain.boredom);
    AppendNumber(payload, ",\"affection\":%.0f", brain.affection);
    payload += std::string(",\"quiet\":") + (brain.quiet ? "true" : "false");
    payload += std::string(",\"online\":") + (brain.online ? "true" : "false");
    payload += std::string(",\"sleeping\":") + (brain.sleeping ? "true" : "false");
    payload += std::string(",\"brain\":") + (has_brain ? "true" : "false");
    payload += std::string(",\"presence\":") + (presence ? "true" : "false");
    if (presence) {
        AppendNumber(payload, ",\"distance_cm\":%.0f", sensors.radar_distance_m * 100.0f);
    }
    if (sensors.aht_valid) {
        AppendNumber(payload, ",\"temp_c\":%.1f", sensors.temp_c);
        AppendNumber(payload, ",\"hum_pct\":%.1f", sensors.rh_pct);
    }
    if (sensors.light_valid) {
        AppendNumber(payload, ",\"lux\":%.0f", sensors.lux);
    }
    payload += ",\"app\":\"face\",\"expression\":\"" + expression + "\"";
    {
        char buffer[48];
        std::snprintf(buffer, sizeof(buffer), ",\"ts\":%lld}", ts);
        payload += buffer;
    }

    const int id = esp_mqtt_client_publish(client, g_state_topic.c_str(), payload.c_str(),
                                           static_cast<int>(payload.size()), 1, 1);
    if (id < 0) {
        ESP_LOGW(kTag, "state publish failed (mqtt publish returned %d)", id);
    } else {
        ESP_LOGI(kTag, "state published (%u bytes) -> %s", static_cast<unsigned>(payload.size()),
                 g_state_topic.c_str());
    }
}

void HandleCommand(const char* data, int length) {
    cJSON* root = cJSON_ParseWithLength(data, static_cast<size_t>(length));
    if (root == nullptr) {
        return;
    }
    cJSON* cmd = cJSON_GetObjectItem(root, "cmd");
    if (!cJSON_IsString(cmd)) {
        cJSON_Delete(root);
        return;
    }
    std::string command(cmd->valuestring);
    std::string text;
    cJSON* args = cJSON_GetObjectItem(root, "args");
    if (cJSON_IsObject(args)) {
        cJSON* text_item = cJSON_GetObjectItem(args, "text");
        if (cJSON_IsString(text_item) && text_item->valuestring != nullptr) {
            text.assign(text_item->valuestring, strnlen(text_item->valuestring, 160));
        }
    }
    cJSON_Delete(root);

    ESP_LOGI(kTag, "bus command '%s' (%u chars)", command.c_str(), static_cast<unsigned>(text.size()));
    std::printf("[bus] cmd=%s text=%s\n", command.c_str(), text.c_str());
    std::fflush(stdout);
    if (!text.empty() && (command == "say_hint" || command == "notify")) {
        Application::GetInstance().Schedule([text]() {
            Board::GetInstance().GetDisplay()->ShowNotification(text.c_str(), 6000);
        });
    }
}

void MqttEventHandler(void* /*arg*/, esp_event_base_t /*base*/, int32_t event_id, void* event_data) {
    auto* event = static_cast<esp_mqtt_event_handle_t>(event_data);
    switch (event_id) {
        case MQTT_EVENT_CONNECTED: {
            g_connected.store(true);
            if (!g_cmd_topic.empty()) {
                esp_mqtt_client_subscribe_single(event->client, g_cmd_topic.c_str(), 1);
            }
            ESP_LOGI(kTag, "MQTTS connected to %s as %s", g_uri.c_str(), g_username.c_str());
            std::printf("[bus] connected %s user=%s device=%s\n", g_uri.c_str(),
                        g_username.c_str(), g_device_id.c_str());
            std::fflush(stdout);
            PublishState();
            break;
        }
        case MQTT_EVENT_DISCONNECTED:
            if (g_connected.exchange(false)) {
                ESP_LOGW(kTag, "MQTTS disconnected; auto-reconnect in progress");
            }
            break;
        case MQTT_EVENT_ERROR:
            if (event != nullptr && event->error_handle != nullptr) {
                ESP_LOGW(kTag, "MQTTS error type=%d tls_stack=%d", event->error_handle->error_type,
                         event->error_handle->esp_tls_stack_err);
            }
            break;
        case MQTT_EVENT_DATA:
            if (event != nullptr && event->data != nullptr && event->topic != nullptr &&
                event->topic_len == static_cast<int>(g_cmd_topic.size()) &&
                std::memcmp(event->topic, g_cmd_topic.c_str(), g_cmd_topic.size()) == 0 &&
                event->current_data_offset == 0 && event->data_len == event->total_data_len) {
                HandleCommand(event->data, event->data_len);
            }
            break;
        default:
            break;
    }
}

void StopClient() {
    auto* client = g_client.exchange(nullptr);
    g_connected.store(false);
    if (client != nullptr) {
        esp_mqtt_client_stop(client);
        esp_mqtt_client_destroy(client);
    }
}

bool StartClient(const std::string& uri, const std::string& username, const std::string& password) {
    StopClient();
    if (uri.rfind("mqtts://", 0) != 0 || uri.size() > 160) {
        ESP_LOGE(kTag, "invalid bus URI (must start with mqtts://): %s", uri.c_str());
        return false;
    }
    if (!ValidSegment(username, 64) || !ValidSegment(password, 128, true)) {
        ESP_LOGE(kTag, "invalid bus username or password");
        return false;
    }
    g_uri = uri;
    g_username = username;
    g_password = password;
    g_device_id = SystemInfo::GetMacAddress();
    g_state_topic = "xiaokou/" + g_device_id + "/state";
    g_cmd_topic = "xiaokou/" + g_device_id + "/cmd";

    esp_mqtt_client_config_t mqtt{};
    mqtt.broker.address.uri = g_uri.c_str();
    // 私有 CA：服务器证书 SAN 含 ECS 公网 IP；用公网 IP 连接时做完整校验。
    mqtt.broker.verification.certificate = kXiaokouBusDefaultCaPem;
    mqtt.credentials.client_id = g_device_id.c_str();
    mqtt.credentials.username = g_username.c_str();
    mqtt.credentials.authentication.password = g_password.c_str();
    mqtt.session.keepalive = 60;
    mqtt.network.reconnect_timeout_ms = 3000;
    mqtt.buffer.size = 2048;

    esp_mqtt_client_handle_t client = esp_mqtt_client_init(&mqtt);
    if (client == nullptr) {
        ESP_LOGE(kTag, "esp_mqtt_client_init failed");
        return false;
    }
    esp_err_t err = esp_mqtt_client_register_event(client, MQTT_EVENT_ANY, MqttEventHandler, nullptr);
    if (err == ESP_OK) {
        g_client.store(client);
        err = esp_mqtt_client_start(client);
    }
    if (err != ESP_OK) {
        g_client.store(nullptr);
        esp_mqtt_client_destroy(client);
        ESP_LOGE(kTag, "failed to start mqtt client: %s", esp_err_to_name(err));
        return false;
    }
    ESP_LOGI(kTag, "connecting %s (user=%s device=%s)", g_uri.c_str(), g_username.c_str(),
             g_device_id.c_str());
    return true;
}

void PublishTaskEntry(void*) {
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(kPublishPeriodMs));
        if (g_connected.load()) {
            PublishState();
        }
    }
}

int BusCommand(void* /*context*/, int argc, char** argv) {
    if (argc < 2 || std::strcmp(argv[1], "status") == 0) {
        auto* client = g_client.load();
        Settings settings(kNvsNamespace, false);
        const std::string uri = settings.GetString("uri", CONFIG_XIAOKOU_BUS_URI);
        const std::string user = settings.GetString("user", CONFIG_XIAOKOU_BUS_USERNAME);
        const bool has_password = !settings.GetString("pass", "").empty();
        std::printf("[bus] connected=%d client=%s uri=%s user=%s password=%s device=%s\n",
                    g_connected.load() ? 1 : 0, client != nullptr ? "started" : "stopped",
                    uri.c_str(), user.c_str(), has_password ? "set" : "unset",
                    g_device_id.c_str());
        if (!g_device_id.empty()) {
            std::printf("[bus] state_topic=xiaokou/%s/state cmd_topic=xiaokou/%s/cmd\n",
                        g_device_id.c_str(), g_device_id.c_str());
        }
        return 0;
    }
    if (std::strcmp(argv[1], "set") == 0 && argc >= 5) {
        Settings settings(kNvsNamespace, true);
        settings.SetString("uri", argv[2]);
        settings.SetString("user", argv[3]);
        settings.SetString("pass", argv[4]);
        if (StartClient(argv[2], argv[3], argv[4])) {
            std::puts("[bus] saved; connecting...");
        } else {
            std::puts("[bus] saved, but failed to start (check URI/credentials)");
            return 1;
        }
        return 0;
    }
    if (std::strcmp(argv[1], "publish") == 0) {
        PublishState();
        std::printf("[bus] publish requested (connected=%d)\n", g_connected.load() ? 1 : 0);
        return 0;
    }
    if (std::strcmp(argv[1], "clear") == 0) {
        Settings settings(kNvsNamespace, true);
        settings.EraseAll();
        StopClient();
        g_uri.clear();
        g_username.clear();
        g_password.clear();
        std::puts("[bus] credentials cleared, disconnected");
        return 0;
    }
    std::puts("usage: bus status | bus set <mqtts://host:port> <username> <password> | bus publish | bus clear");
    return 1;
}

void RegisterBusCommand() {
    esp_console_cmd_t cmd{};
    cmd.command = "bus";
    cmd.help = "XiaoKou MQTTS device bus: bus status | set <uri> <user> <pass> | publish | clear";
    cmd.hint = nullptr;
    cmd.func_w_context = BusCommand;
    cmd.context = nullptr;
    cmd.argtable = nullptr;
    const esp_err_t err = esp_console_cmd_register(&cmd);
    if (err != ESP_OK) {
        ESP_LOGW(kTag, "bus console command unavailable: %s", esp_err_to_name(err));
    }
}

// 板级构造函数在 lwIP/esp_netif 初始化之前运行：此时直接启动 esp-mqtt 会在
// tcpip_send_msg_wait_sem 断言崩溃（IDF: Invalid mbox）并重启循环。因此开机自动
// 连接必须延后到网络栈就绪之后；串口 `bus set` 是在系统启动完成后执行，可直接连。
void DeferredStartTask(void*) {
    vTaskDelay(pdMS_TO_TICKS(6000));
    if (!g_password.empty()) {
        ESP_LOGI(kTag, "deferred bus start after network stack init");
        StartClient(g_uri, g_username, g_password);
    }
    vTaskDelete(nullptr);
}

}  // namespace

void StartXiaokouDeviceBus() {
    RegisterBusCommand();
    if (!g_task_started.exchange(true)) {
        if (xTaskCreate(PublishTaskEntry, "xk_bus", 4096, nullptr, 2, nullptr) != pdPASS) {
            g_task_started.store(false);
            ESP_LOGE(kTag, "failed to create bus publish task");
        }
    }

    Settings settings(kNvsNamespace, false);
    const std::string uri = settings.GetString("uri", CONFIG_XIAOKOU_BUS_URI);
    const std::string username = settings.GetString("user", CONFIG_XIAOKOU_BUS_USERNAME);
    const std::string password = settings.GetString("pass", "");
    if (uri.empty() || password.empty()) {
        ESP_LOGI(kTag, "bus not configured (password in NVS xk_bus/pass); use serial `bus set <uri> <user> <password>`");
        std::printf("[bus] not configured: use `bus set mqtts://<ecs-ip>:8883 <username> <password>`\n");
        std::fflush(stdout);
        return;
    }
    g_uri = uri;
    g_username = username;
    g_password = password;
    if (xTaskCreate(DeferredStartTask, "xk_bus_start", 4096, nullptr, 2, nullptr) != pdPASS) {
        ESP_LOGE(kTag, "failed to create deferred bus start task");
    }
}

bool XiaokouDeviceBusConnected() { return g_connected.load(); }
