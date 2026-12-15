#ifndef _ENDPOINT_MANAGER_H_
#define _ENDPOINT_MANAGER_H_

#include <cstdint>
#include <mutex>
#include <string>

/**
 * 双端点管理：自建 ECS 优先，官方服务兜底（docs/01-系统架构.md §4）。
 *
 * - primary：自建端点的 OTA 地址，取 Kconfig CONFIG_XIAOKOU_PRIMARY_OTA_URL；
 *   仅为空时才回退到上游的 NVS "wifi/ota_url" / CONFIG_OTA_URL。两者都为空表示
 *   未启用双端点，行为与上游完全一致。
 * - fallback：兜底端点的 OTA 地址（Kconfig CONFIG_XIAOKOU_FALLBACK_OTA_URL）。
 * - 当前端点记录在 NVS "endpoint/fallback"（1 = 正在使用兜底），重启后保持。
 * - 失败计数只保存在内存：单次尝试超过 kSlowAttemptMs，或连续失败 kMaxFailures 次，
 *   切到兜底端点；任一次成功后清零。
 * - 兜底期间由 Application 在空闲时每隔 kProbeIntervalMs 探测一次 primary，恢复后切回。
 *
 * 本类只做状态与地址选择，不发起任何网络请求；OTA 请求由 Ota 负责。
 */
class EndpointManager {
public:
    static EndpointManager& GetInstance() {
        static EndpointManager instance;
        return instance;
    }
    EndpointManager(const EndpointManager&) = delete;
    EndpointManager& operator=(const EndpointManager&) = delete;

    static constexpr int kMaxFailures = 3;
    static constexpr int kSlowAttemptMs = 5000;
    static constexpr int64_t kProbeIntervalMs = 30 * 60 * 1000;

    /** primary 与 fallback 都已配置，可以自动切换。 */
    bool HasDualEndpoints() const { return !primary_url_.empty() && !fallback_url_.empty(); }
    bool UsingFallback() const;
    void SetUsingFallback(bool fallback);

    const std::string& PrimaryOtaUrl() const { return primary_url_; }
    const std::string& FallbackOtaUrl() const { return fallback_url_; }

    /**
     * 当前端点的 OTA 地址。
     * 未配置自建端点时返回空串，调用方（Ota）应沿用上游默认逻辑。
     */
    std::string ActiveOtaUrl() const;

    /**
     * 记录一次失败。返回 true 表示已切换到兜底端点，调用方需要向兜底 OTA
     * 重新获取 websocket 配置。已在兜底端点上时永远返回 false。
     */
    bool ReportFailure(int elapsed_ms);
    void ReportSuccess();

    /** 是否处于兜底端点且已超过探测间隔。 */
    bool ShouldProbePrimary() const;

private:
    EndpointManager();

    std::string primary_url_;
    std::string fallback_url_;

    mutable std::mutex mutex_;
    bool using_fallback_ = false;
    int failures_ = 0;
    int64_t fallback_since_us_ = 0;
};

#endif  // _ENDPOINT_MANAGER_H_
