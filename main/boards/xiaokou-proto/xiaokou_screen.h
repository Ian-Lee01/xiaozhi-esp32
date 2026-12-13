#pragma once
#include <driver/i2c_master.h>
#include <esp_lcd_panel_io.h>
#include <esp_lcd_panel_ops.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <atomic>
#include <string_view>
#include "backlight.h"
#include "display.h"
#include "xiaokou_core/face/face_engine.h"

class XiaokouScreen : public Display, public Backlight {
public:
    static XiaokouScreen& Instance();
    esp_err_t Start(i2c_master_bus_handle_t bus);
    bool SetEmotion(const char* emotion) override;
    void Playback(const int16_t* pcm, int count);
    void Update(xk::face::FaceEngine& engine, xk::face::Expression requested, float gaze, float dt);
    void Diagnostics(std::string_view mode);

private:
    bool Lock(int) override { return true; }
    void Unlock() override {}
    void SetBrightnessImpl(uint8_t value) override;
    static void TouchIrq(void* arg);
    void PollTouch();
    void Run();
    esp_err_t Flush(bool qr);
    esp_lcd_panel_handle_t panel_{};
    esp_lcd_panel_io_handle_t io_{};
    i2c_master_dev_handle_t touch_{};
    QueueHandle_t frames_{};
    uint32_t* pixels_{};
    uint16_t* stripe_{};
    uint32_t* previous_{};
    std::atomic<int> peak_{};
    std::atomic<unsigned> draws_{}, contacts_{};
    std::atomic<int64_t> preview_until_{}, still_until_{};
    int x_{}, y_{};
    unsigned last_touch_{};
    std::atomic<bool> pending_{};
    bool interrupt_{};
    bool pressed_{};
    bool sent_last_frame_{};
};
