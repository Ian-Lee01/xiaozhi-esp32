#include "endpoint_manager.h"

#include "settings.h"

#include <esp_log.h>
#include <esp_timer.h>
#include <ota_url.h>

#define TAG "Endpoint"

namespace {

constexpr const char* kNamespace = "endpoint";
constexpr const char* kFallbackKey = "fallback";

std::string SanitizeUrl(const std::string& url, const char* what) {
    if (url.empty()) {
        return {};
    }
    if (!wifi_config::IsValidOtaUrl(url)) {
        ESP_LOGW(TAG, "Ignoring invalid %s OTA URL: %s", what, url.c_str());
        return {};
    }
    return url;
}

}  // namespace

EndpointManager::EndpointManager() {
    // 自建端点以编译期 Kconfig 为准：设备此前连过官方服务，NVS "wifi/ota_url"
    // 里存的几乎一定是官方 OTA 地址，绝不能让旧值覆盖自建端点。
    // 只有未配置 Kconfig 自建地址时，才沿用上游「NVS 优先」的行为。
    std::string url = SanitizeUrl(CONFIG_XIAOKOU_PRIMARY_OTA_URL, "primary");
    if (url.empty()) {
        Settings wifi("wifi", false);
        url = SanitizeUrl(wifi.GetString("ota_url"), "saved");
    }
    primary_url_ = url;
    fallback_url_ = SanitizeUrl(CONFIG_XIAOKOU_FALLBACK_OTA_URL, "fallback");
    if (!primary_url_.empty() && primary_url_ == fallback_url_) {
        fallback_url_.clear();  // 两个地址相同等于没有兜底
    }

    if (HasDualEndpoints()) {
        Settings settings(kNamespace, true);
        using_fallback_ = settings.GetInt(kFallbackKey, 0) != 0;
        fallback_since_us_ = esp_timer_get_time();
        ESP_LOGI(TAG, "Dual endpoints: primary=%s fallback=%s active=%s", primary_url_.c_str(),
                 fallback_url_.c_str(), using_fallback_ ? "fallback" : "primary");
    } else if (!primary_url_.empty()) {
        ESP_LOGI(TAG, "Self-hosted endpoint without fallback: %s", primary_url_.c_str());
    }
}

bool EndpointManager::UsingFallback() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return using_fallback_;
}

void EndpointManager::SetUsingFallback(bool fallback) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (using_fallback_ == fallback) {
        return;
    }
    using_fallback_ = fallback;
    failures_ = 0;
    if (HasDualEndpoints()) {
        Settings settings(kNamespace, true);
        settings.SetInt(kFallbackKey, fallback ? 1 : 0);
    }
    if (fallback) {
        fallback_since_us_ = esp_timer_get_time();
    }
}

std::string EndpointManager::ActiveOtaUrl() const {
    if (primary_url_.empty()) {
        return {};
    }
    if (fallback_url_.empty() || !UsingFallback()) {
        return primary_url_;
    }
    return fallback_url_;
}

bool EndpointManager::ReportFailure(int elapsed_ms) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!HasDualEndpoints() || using_fallback_) {
        return false;
    }
    failures_++;
    const bool slow = elapsed_ms > kSlowAttemptMs;
    if (failures_ < kMaxFailures && !slow) {
        ESP_LOGW(TAG, "Primary endpoint failed (%d/%d, %d ms)", failures_, kMaxFailures, elapsed_ms);
        return false;
    }
    ESP_LOGW(TAG, "Primary endpoint unavailable (%s), switching to fallback: %s",
             slow ? "single attempt too slow" : "too many failures", fallback_url_.c_str());
    using_fallback_ = true;
    failures_ = 0;
    fallback_since_us_ = esp_timer_get_time();
    Settings settings(kNamespace, true);
    settings.SetInt(kFallbackKey, 1);
    return true;
}

void EndpointManager::ReportSuccess() {
    std::lock_guard<std::mutex> lock(mutex_);
    failures_ = 0;
}

bool EndpointManager::ShouldProbePrimary() const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!HasDualEndpoints() || !using_fallback_) {
        return false;
    }
    return (esp_timer_get_time() - fallback_since_us_) / 1000 >= kProbeIntervalMs;
}
