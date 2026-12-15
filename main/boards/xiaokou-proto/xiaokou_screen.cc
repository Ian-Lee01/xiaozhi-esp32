#include "xiaokou_screen.h"
#include <driver/ledc.h>
#include <driver/spi_master.h>
#include <esp_check.h>
#include <esp_lcd_panel_vendor.h>
#include <src/libs/qrcode/qrcodegen.h>
#include <algorithm>
#include <cmath>
#include <cstring>
#include "application.h"
#include "config.h"
#include "lvgl_font.h"
#include "settings.h"
#include "wifi_manager.h"
#include "xiaokou_apps.h"
#include "xiaokou_core/face/face_renderer.h"
#include "xiaokou_peripherals.h"

LV_FONT_DECLARE(BUILTIN_TEXT_FONT);
LV_FONT_DECLARE(font_noto_sans_basic_20_4);

namespace {
constexpr char kTag[] = "XkScreen";
constexpr int W = 240, H = 280, Rows = 20;
constexpr int kQrVersion = 6;
using namespace xk::face;
struct ScreenFrame {
    FaceFrame face;
    int x, y;
};

// P169H020-CTP-V2 supplier sequence, docs/液晶屏/ST7789P3 + HSD1.69IPS.
// The IDF driver already sent SLPOUT and MADCTL. Finish the 120 ms wake delay.
esp_err_t ConfigureGlass(esp_lcd_panel_io_handle_t io) {
    vTaskDelay(pdMS_TO_TICKS(20));
    struct Command {
        uint8_t reg, size, data[14];
    };
    static constexpr Command init[] = {
        {0x3a, 1, {0x05}},
        {0xb2, 5, {0x0b, 0x0b, 0, 0x33, 0x33}},
        {0xb7, 1, {0x11}},
        {0xbb, 1, {0x2f}},
        {0xc0, 1, {0x2c}},
        {0xc2, 1, {1}},
        {0xc3, 1, {0x0d}},
        {0xc4, 1, {0x20}},
        {0xc6, 1, {0x13}},  // 60 Hz
        {0xd0, 2, {0xa4, 0xa1}},
        {0xd6, 1, {0xa1}},
        {0xe0, 14, {0xf0, 4, 7, 9, 7, 0x13, 0x25, 0x33, 0x3c, 0x34, 0x10, 0x10, 0x29, 0x32}},
        {0xe1, 14, {0xf0, 5, 8, 0x0a, 9, 5, 0x25, 0x32, 0x3b, 0x3b, 0x17, 0x18, 0x2e, 0x37}},
        {0xe4, 3, {0x25, 0, 0}},
    };
    for (const auto& c : init) {
        ESP_RETURN_ON_ERROR(esp_lcd_panel_io_tx_param(io, c.reg, c.data, c.size), kTag,
                            "panel register %02x", c.reg);
    }
    return ESP_OK;
}
uint32_t Millis() { return esp_timer_get_time() / 1000; }
}  // namespace

XiaokouScreen& XiaokouScreen::Instance() {
    static XiaokouScreen screen;
    return screen;
}

esp_err_t XiaokouScreen::Start(i2c_master_bus_handle_t bus) {
    spi_bus_config_t spi{};
    spi.sclk_io_num = kLcdClock;
    spi.mosi_io_num = kLcdData;
    spi.miso_io_num = spi.quadwp_io_num = spi.quadhd_io_num = -1;
    spi.max_transfer_sz = W * Rows * 2;
    ESP_RETURN_ON_ERROR(spi_bus_initialize(SPI2_HOST, &spi, SPI_DMA_CH_AUTO), kTag, "SPI");
    esp_lcd_panel_io_spi_config_t cfg{};
    cfg.cs_gpio_num = kLcdCs;
    cfg.dc_gpio_num = kLcdDc;
    cfg.pclk_hz = 40000000;
    cfg.lcd_cmd_bits = cfg.lcd_param_bits = 8;
    cfg.trans_queue_depth = 2;
    ESP_RETURN_ON_ERROR(esp_lcd_new_panel_io_spi(SPI2_HOST, &cfg, &io_), kTag, "IO");
    esp_lcd_panel_dev_config_t panel{};
    panel.reset_gpio_num = kLcdReset;
    panel.rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB;
    panel.bits_per_pixel = 16;
    ESP_RETURN_ON_ERROR(esp_lcd_new_panel_st7789(io_, &panel, &panel_), kTag, "ST7789");
    // GPIO13 resets both chips. Never pulse it again when attaching touch.
    ESP_RETURN_ON_ERROR(esp_lcd_panel_reset(panel_), kTag, "reset");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_init(panel_), kTag, "init");
    ESP_RETURN_ON_ERROR(ConfigureGlass(io_), kTag, "HSD IPS");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_set_gap(panel_, 0, 20), kTag, "offset");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_invert_color(panel_, true), kTag, "invert");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_disp_on_off(panel_, true), kTag, "on");
    if (bus) {
        i2c_device_config_t dev{};
        dev.device_address = 0x15;
        dev.scl_speed_hz = 100000;
        if (i2c_master_bus_add_device(bus, &dev, &touch_) == ESP_OK) {
            uint8_t reg = 0xa7, id = 0;
            auto err = i2c_master_transmit_receive(touch_, &reg, 1, &id, 1, 20);
            if (err != ESP_OK) {
                vTaskDelay(pdMS_TO_TICKS(50));
                err = i2c_master_transmit_receive(touch_, &reg, 1, &id, 1, 20);
            }
            ESP_LOGI(kTag, "CST816 ID=0x%02x %s", id, esp_err_to_name(err));
            gpio_config_t irq{};
            irq.pin_bit_mask = 1ULL << kTouchIrq;
            irq.mode = GPIO_MODE_INPUT;
            irq.pull_up_en = GPIO_PULLUP_ENABLE;
            irq.intr_type = GPIO_INTR_NEGEDGE;
            gpio_config(&irq);
            // The board buttons already installed the GPIO ISR service.
            interrupt_ = gpio_isr_handler_add(kTouchIrq, TouchIrq, this) == ESP_OK;
        }
    }
    // Arm servos use timer 0 and vibration uses timer 1.
    ledc_timer_config_t timer{};
    timer.speed_mode = LEDC_LOW_SPEED_MODE;
    timer.timer_num = LEDC_TIMER_2;
    timer.duty_resolution = LEDC_TIMER_10_BIT;
    timer.freq_hz = 20000;
    timer.clk_cfg = LEDC_USE_XTAL_CLK;
    ESP_RETURN_ON_ERROR(ledc_timer_config(&timer), kTag, "PWM");
    ledc_channel_config_t ch{};
    ch.gpio_num = kLcdBacklight;
    ch.speed_mode = LEDC_LOW_SPEED_MODE;
    ch.timer_sel = timer.timer_num;
    ch.channel = LEDC_CHANNEL_3;
    ESP_RETURN_ON_ERROR(ledc_channel_config(&ch), kTag, "backlight");
    pixels_ = static_cast<uint32_t*>(heap_caps_malloc(W * H, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    // Optional PSRAM cache. Fall back to full transfers if unavailable.
    previous_ =
        static_cast<uint32_t*>(heap_caps_malloc(W * H, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    stripe_ = static_cast<uint16_t*>(
        heap_caps_malloc(W * Rows * 2, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL));
    frames_ = xQueueCreate(1, sizeof(ScreenFrame));
    if (!pixels_ || !stripe_ || !frames_)
        return ESP_ERR_NO_MEM;
    width_ = W;
    height_ = H;
    StartDeskView();
    if (xTaskCreatePinnedToCore([](void* arg) { static_cast<XiaokouScreen*>(arg)->Run(); },
                                "xk_lcd", 8192, this, 2, nullptr, 1) != pdPASS)
        return ESP_ERR_NO_MEM;
    Settings settings("display");
    const int saved = settings.GetInt("brightness", 100);
    SetBrightness(saved > 0 && saved <= 100 ? saved : 100);
    return ESP_OK;
}
void XiaokouScreen::SetBrightnessImpl(uint8_t value) {
    if (value == 100) {
        // Keep the S8050 fully on without a PWM low pulse.
        ledc_stop(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_3, 1);
        return;
    }
    ledc_set_duty_and_update(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_3, 1023 * value / 100, 0);
}
void XiaokouScreen::Playback(const int16_t* pcm, int count) {
    int peak = 0;
    for (int i = 0; i < count; i++)
        peak = std::max(peak, std::abs(int(pcm[i])));
    peak_.store(peak);
}
void IRAM_ATTR XiaokouScreen::TouchIrq(void* arg) {
    static_cast<XiaokouScreen*>(arg)->pending_.store(true);
}

void XiaokouScreen::PollTouch() {
    if (!touch_)
        return;
    const auto now = Millis();
    if (!interrupt_ || pending_.exchange(false) || gpio_get_level(kTouchIrq) == 0) {
        uint8_t reg = 2, data[5]{};
        if (i2c_master_transmit_receive(touch_, &reg, 1, data, sizeof(data), 10) == ESP_OK) {
            int x = ((data[1] & 15) << 8) | data[2], y = ((data[3] & 15) << 8) | data[4];
            if ((data[0] & 15) == 1 && x < W && y < H) {
                if (!pressed_)
                    ESP_LOGI(kTag, "down %d,%d", x, y);
                x_ = x;
                y_ = y;
                pressed_ = true;
                last_touch_ = now;
                contacts_++;
            } else if (pressed_)
                last_touch_ = now - 120;
        }
    }
    if (pressed_ && now - last_touch_ >= 120) {
        pressed_ = false;
        ESP_LOGI(kTag, "up %d,%d", x_, y_);
    }
}
void XiaokouScreen::Update(FaceEngine& engine, float dt) {
    PollTouch();
    if (Application::GetInstance().GetDeviceState() == kDeviceStateSpeaking) {
        engine.set_expression(Expression::Speaking);
        engine.set_audio_level(std::min(1.f, peak_.exchange(0) / 14000.f));
    }
    engine.update(dt);
    if (frames_) {
        ScreenFrame next{engine.frame(), pressed_ ? x_ : -1, y_};
        if (pressed_) {
            // Touch bypasses the slow, small radar gaze spring. Positive screen Y points down.
            for (auto& eye : next.face.eyes) {
                eye.cx = std::clamp(eye.cx - next.face.gaze_x * engine.config().gaze_shift_x +
                                        0.15f * (2.f * x_ / W - 1),
                                    eye.half_w + 0.015f, 1.f - eye.half_w - 0.015f);
                eye.cy = std::clamp(eye.cy + next.face.gaze_y * engine.config().gaze_shift_y +
                                        0.24f * (2.f * y_ / H - 1),
                                    eye.half_h + 0.015f, 1.f - eye.half_h - 0.015f);
            }
        }
        xQueueOverwrite(frames_, &next);
    }
}

void XiaokouScreen::Diagnostics(std::string_view mode) {
    if (mode == "still")
        still_until_ = esp_timer_get_time() + 30000000;
    if (mode == "live")
        still_until_ = preview_until_ = 0;
    if (mode == "full")
        SetBrightness(100);
    if (mode == "pwm")
        SetBrightness(75);
    if (mode == "qr")
        preview_until_ = esp_timer_get_time() + 10000000;
    printf("[screen] frames=%u touch_samples=%u brightness=%u desk_frames=%u errors=%u\n",
           draws_.load(), contacts_.load(), brightness(), ui_draws_.load(), draw_errors_.load());
    printf("[screen] banner_frames=%u glance_frames=%u\n", banner_frames_.load(),
           glance_frames_.load());
}

bool XiaokouScreen::SetTextFont(std::shared_ptr<LvglFont> font) {
    if (!ui_display_ || !font || !font->font()) {
        return false;
    }
    const std::lock_guard lock(font_mutex_);
    requested_font_ = std::move(font);
    return true;
}

void XiaokouScreen::StartDeskView() {
    lv_init();
    lv_tick_set_cb(Millis);
    ui_display_ = lv_display_create(W, H);
    if (!ui_display_) {
        ESP_LOGE(kTag, "Could not create desk display");
        return;
    }

    // The screen task drives both renderers using the same panel and DMA stripe.
    lv_timer_pause(lv_display_get_refr_timer(ui_display_));
    lv_display_set_color_format(ui_display_, LV_COLOR_FORMAT_RGB565);
    lv_display_set_buffers(ui_display_, stripe_, nullptr, W * Rows * sizeof(*stripe_),
                           LV_DISPLAY_RENDER_MODE_PARTIAL);
    lv_display_set_user_data(ui_display_, this);
    lv_display_set_flush_cb(ui_display_, [](lv_display_t* display, const lv_area_t* area,
                                            uint8_t* color_map) {
        auto& screen = *static_cast<XiaokouScreen*>(lv_display_get_user_data(display));
        const auto width = lv_area_get_width(area);
        const auto height = lv_area_get_height(area);
        const auto stride = lv_display_get_buf_active(display)->header.stride;
        auto* packed = reinterpret_cast<uint16_t*>(color_map);
        for (int y = 0; y < height; ++y) {
            const auto* row = reinterpret_cast<const uint16_t*>(color_map + y * stride);
            for (int x = 0; x < width; ++x)
                *packed++ = __builtin_bswap16(row[x]);
        }
        const auto err = screen.DrawStripe(area->x1, area->y1, area->x2 + 1, area->y2 + 1,
                                           color_map);
        if (lv_display_flush_is_last(display) && err == ESP_OK)
            ++screen.ui_draws_;
        lv_display_flush_ready(display);
    });

    auto* layer = lv_display_get_layer_top(ui_display_);
    ui_face_ = lv_canvas_create(layer);
    lv_canvas_set_buffer(ui_face_, pixels_, W / 2, H / 2, LV_COLOR_FORMAT_ARGB8888);
    lv_obj_set_pos(ui_face_, 0, 0);
    lv_obj_set_style_transform_pivot_x(ui_face_, 0, 0);
    lv_obj_set_style_transform_pivot_y(ui_face_, 0, 0);
    lv_obj_set_style_transform_scale_x(ui_face_, 512, 0);
    lv_obj_set_style_transform_scale_y(ui_face_, 512, 0);
    desk_view_.mount(layer, 0, 0, W, &font_noto_sans_basic_20_4, &BUILTIN_TEXT_FONT,
                     XiaokouAppsControl, XiaokouAppsSwipe);

    if (touch_) {
        ui_input_ = lv_indev_create();
        if (ui_input_) {
            lv_indev_set_type(ui_input_, LV_INDEV_TYPE_POINTER);
            lv_indev_set_display(ui_input_, ui_display_);
            lv_indev_set_mode(ui_input_, LV_INDEV_MODE_EVENT);
            lv_indev_set_user_data(ui_input_, this);
            lv_indev_set_read_cb(ui_input_, [](lv_indev_t* indev, lv_indev_data_t* data) {
                auto& screen = *static_cast<XiaokouScreen*>(lv_indev_get_user_data(indev));
                data->point = screen.ui_point_;
                data->state = screen.ui_pressed_ ? LV_INDEV_STATE_PRESSED : LV_INDEV_STATE_RELEASED;
            });
        }
    }
}

bool XiaokouScreen::RefreshDeskView(int x, int y, const FaceFrame& face) {
    if (!ui_display_) {
        return false;
    }
    const auto state = Application::GetInstance().GetDeviceState();
    const bool music_playback = std::string_view(XiaokouAppsActiveId()) == "music" &&
                                (state == kDeviceStateSpeaking || state == kDeviceStateNotifying);
    const bool visible = state == kDeviceStateIdle || music_playback ||
                         state == kDeviceStateWifiConfiguring;
    if (ui_input_ && (x >= 0 || ui_pressed_)) {
        if (visible) {
            ui_pressed_ = x >= 0;
            if (ui_pressed_)
                ui_point_ = {x, y};
            lv_indev_read(ui_input_);
        } else if (ui_pressed_) {
            lv_indev_reset(ui_input_, nullptr);
            ui_pressed_ = false;
        }
    }

    {
        const std::lock_guard lock(font_mutex_);
        if (requested_font_ != applied_font_) {
            desk_view_.set_data_font(requested_font_->font());
            applied_font_ = requested_font_;
        }
    }
    bool banner = false;
    if (!XiaokouAppsUpdateView(desk_view_, visible, banner)) {
        ui_visible_ = false;
        return false;
    }

    if (!ui_visible_) {
        lv_obj_invalidate(lv_display_get_screen_active(ui_display_));
        ui_visible_ = true;
        cache_valid_ = false;
    }
    const bool show_face = XiaokouAppsShowFace();
    if (show_face) {
        RenderFace(face, x, y);
        lv_obj_remove_flag(ui_face_, LV_OBJ_FLAG_HIDDEN);
        lv_obj_invalidate(ui_face_);
    } else {
        lv_obj_add_flag(ui_face_, LV_OBJ_FLAG_HIDDEN);
    }
    const auto frames = ui_draws_.load();
    const auto errors = draw_errors_.load();
    lv_refr_now(ui_display_);
    if (banner && frames != ui_draws_.load() && errors == draw_errors_.load()) {
        ++banner_frames_;
        if (show_face && face.gaze_x > 0.5f && face.gaze_y < -0.6f) {
            ++glance_frames_;
        }
    }
    return true;
}

void XiaokouScreen::RenderFace(const FaceFrame& face, int x, int y) {
    FaceRenderStyle style;
    style.draw_background = false;
    style.glow_radius_frac = 0.009f;
    std::fill_n(pixels_, W * H / 4, 0xff000000);
    xk::face::render_face(face, pixels_, W / 2, H / 2, style);
    if (x >= 0) {
        int cx = x / 2, cy = y / 2;
        for (int row = std::max(0, cy - 6); row <= std::min(H / 2 - 1, cy + 6); ++row) {
            for (int col = std::max(0, cx - 6); col <= std::min(W / 2 - 1, cx + 6); ++col) {
                int d = (col - cx) * (col - cx) + (row - cy) * (row - cy);
                if (d >= 16 && d <= 36)
                    pixels_[row * (W / 2) + col] = 0xffffbd38;
            }
        }
    }
}

esp_err_t XiaokouScreen::DrawStripe(int x, int y, int right, int bottom, const void* data) {
    auto err = esp_lcd_panel_draw_bitmap(panel_, x, y, right, bottom, data);
    if (err == ESP_OK) {
        // Drain DMA before either renderer reuses the stripe.
        err = esp_lcd_panel_io_tx_param(io_, -1, nullptr, 0);
    }
    if (err != ESP_OK) {
        ++draw_errors_;
    }
    return err;
}

esp_err_t XiaokouScreen::Flush(bool qr) {
    bool sent = false;
    for (int top = 0; top < H; top += Rows) {
        // The panel retains unchanged rows. Compare before expanding to RGB565.
        constexpr size_t bytes = W * Rows / 4 * sizeof(uint32_t);
        const int offset = top * W / 4;
        if (previous_ && cache_valid_ &&
            std::memcmp(previous_ + offset, pixels_ + offset, bytes) == 0) {
            continue;
        }
        // Convert each source pixel once, then duplicate columns and rows.
        for (int y = 0; y < Rows; y += 2) {
            auto* row = stripe_ + y * W;
            const auto* src = pixels_ + (top + y) / 2 * (W / 2);
            for (int x = 0; x < W / 2; ++x) {
                auto p = src[x];
                uint16_t rgb = ((p >> 8) & 0xf800) | ((p >> 5) & 0x7e0) | ((p >> 3) & 31);
                row[2 * x] = row[2 * x + 1] = __builtin_bswap16(rgb);
            }
            std::memcpy(row + W, row, W * sizeof(*row));
        }
        ESP_RETURN_ON_ERROR(DrawStripe(0, top, W, top + Rows, stripe_), kTag, "draw");
        if (previous_)
            std::memcpy(previous_ + offset, pixels_ + offset, bytes);
        sent = true;
    }
    cache_valid_ = previous_ != nullptr;
    sent_last_frame_ = sent;
    if (sent && (++draws_ == 1 || qr))
        ESP_LOGI(kTag, "240x280 flushed %s", qr ? "QR" : "eyes");
    return ESP_OK;
}

void XiaokouScreen::Run() {
    ScreenFrame frame{};
    std::string shown;
    while (true) {
        xQueueReceive(frames_, &frame, portMAX_DELAY);
        auto ssid = WifiManager::GetInstance().GetApSsid();
        if (ssid.empty() && preview_until_.load() > esp_timer_get_time())
            ssid = "XiaoKou-Test";
        if (!ssid.empty()) {
            if (shown == ssid)
                continue;
            if (ui_input_)
                lv_indev_reset(ui_input_, nullptr);
            ui_pressed_ = false;
            ui_visible_ = false;
            std::string payload = "WIFI:T:nopass;S:" + ssid + ";;";
            uint8_t tmp[qrcodegen_BUFFER_LEN_FOR_VERSION(kQrVersion)], code[sizeof(tmp)];
            if (!qrcodegen_encodeText(payload.c_str(), tmp, code, qrcodegen_Ecc_MEDIUM, 1,
                                      kQrVersion, qrcodegen_Mask_AUTO, true))
                continue;
            int n = qrcodegen_getSize(code), scale = (W / 2) / (n + 8);
            int left = (W / 2 - n * scale) / 2, top = (H / 2 - n * scale) / 2;
            std::fill_n(pixels_, W * H / 4, 0xffffffff);
            for (int y = 0; y < n * scale; y++)
                for (int x = 0; x < n * scale; x++)
                    if (qrcodegen_getModule(code, x / scale, y / scale))
                        pixels_[(y + top) * (W / 2) + x + left] = 0;
            if (Flush(true) == ESP_OK)
                shown = ssid;
        } else {
            if (RefreshDeskView(frame.x, frame.y, frame.face)) {
                vTaskDelay(1);
                continue;
            }
            if (cache_valid_ && shown.empty() && still_until_.load() > esp_timer_get_time() &&
                frame.x < 0 && frame.face.expression == Expression::Neutral)
                continue;
            shown.clear();
            RenderFace(frame.face, frame.x, frame.y);
            Flush(false);
        }
        // DMA waits yield on active frames. Yield explicitly when no rows changed.
        if (!sent_last_frame_)
            vTaskDelay(1);
    }
}
