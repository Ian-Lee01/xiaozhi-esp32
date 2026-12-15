#pragma once
#include <driver/i2c_master.h>
#include <esp_lcd_panel_io.h>
#include <esp_lcd_panel_ops.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <atomic>
#include <mutex>
#include <string_view>
#include "backlight.h"
#include "display.h"
#include "desk_view.h"
#include "xiaokou_core/face/face_engine.h"

class XiaokouScreen : public Display, public Backlight {
public:
    static XiaokouScreen& Instance();
    esp_err_t Start(i2c_master_bus_handle_t bus);
    bool SetEmotion(const char* emotion) override;
    bool SupportsGuiOperations() const override { return ui_display_ != nullptr; }
    bool SetTextFont(std::shared_ptr<LvglFont> font) override;
    void Playback(const int16_t* pcm, int count);
    void Update(xk::face::FaceEngine& engine, float dt);
    void Diagnostics(std::string_view mode);

private:
    bool Lock(int) override { return true; }
    void Unlock() override {}
    void SetBrightnessImpl(uint8_t value) override;
    static void TouchIrq(void* arg);
    void PollTouch();
    void Run();
    void StartDeskView();
    bool RefreshDeskView(int x, int y, const xk::face::FaceFrame& face);
    void RenderFace(const xk::face::FaceFrame& face, int x, int y);
    esp_err_t DrawStripe(int x, int y, int right, int bottom, const void* data);
    esp_err_t Flush(bool qr);
    esp_lcd_panel_handle_t panel_{};
    esp_lcd_panel_io_handle_t io_{};
    i2c_master_dev_handle_t touch_{};
    QueueHandle_t frames_{};
    uint32_t* pixels_{};
    uint16_t* stripe_{};
    uint32_t* previous_{};
    lv_display_t* ui_display_{};
    lv_indev_t* ui_input_{};
    lv_obj_t* ui_face_{};
    xk::apps::DeskView desk_view_;
    lv_point_t ui_point_{};
    bool ui_pressed_{};
    bool ui_visible_{};
    bool cache_valid_{};
    std::mutex font_mutex_;
    std::shared_ptr<LvglFont> requested_font_;
    std::shared_ptr<LvglFont> applied_font_;
    std::atomic<int> peak_{};
    std::atomic<unsigned> ui_draws_{};
    std::atomic<unsigned> banner_frames_{}, glance_frames_{};
    std::atomic<unsigned> draw_errors_{};
    std::atomic<unsigned> draws_{}, contacts_{};
    std::atomic<int64_t> preview_until_{}, still_until_{};
    int x_{}, y_{};
    unsigned last_touch_{};
    std::atomic<bool> pending_{};
    bool interrupt_{};
    bool pressed_{};
    bool sent_last_frame_{};
};
