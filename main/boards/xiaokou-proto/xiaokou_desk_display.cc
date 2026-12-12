#include "xiaokou_desk_display.h"

#include <esp_timer.h>
#include <cstring>

#include "application.h"
#include "config.h"
#include "xiaokou_brain.h"

#if CONFIG_XIAOKOU_PROTO_LCD

#include <driver/ledc.h>
#include <driver/spi_master.h>
#include <esp_heap_caps.h>
#include <esp_lcd_panel_vendor.h>
#include <esp_lcd_touch_cst816s.h>
#include <esp_lvgl_port.h>

#include "backlight.h"
#include "desk_view.h"
#include "lcd_display.h"
#include "lvgl_theme.h"
#include "xiaokou_apps.h"
#include "xiaokou_core/face/face_renderer.h"
#include "xiaokou_peripherals.h"

LV_FONT_DECLARE(BUILTIN_TEXT_FONT);
LV_FONT_DECLARE(font_noto_sans_basic_20_4);

namespace {

constexpr char kTag[] = "XkDeskLcd";
constexpr int kWidth = 240;
constexpr int kHeight = 280;
// The vector renderer runs on a half-resolution PSRAM buffer. LVGL draws
// the UI and text at the panel's full resolution.
constexpr int kFaceWidth = kWidth / 2;
constexpr int kFaceHeight = kHeight / 2;

class DeskBacklight final : public Backlight {
public:
    bool init() {
        ledc_timer_config_t timer{};
        timer.speed_mode = LEDC_LOW_SPEED_MODE;
        timer.duty_resolution = LEDC_TIMER_10_BIT;
        timer.timer_num = LEDC_TIMER_2;
        timer.freq_hz = 25'000;
        timer.clk_cfg = LEDC_AUTO_CLK;
        if (ledc_timer_config(&timer) != ESP_OK) {
            return false;
        }
        ledc_channel_config_t channel{};
        channel.gpio_num = kLcdBacklight;
        channel.speed_mode = LEDC_LOW_SPEED_MODE;
        channel.channel = LEDC_CHANNEL_3;
        channel.timer_sel = LEDC_TIMER_2;
        return ledc_channel_config(&channel) == ESP_OK;
    }

    void SetBrightnessImpl(uint8_t brightness) override {
        ledc_set_duty_and_update(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_3, 1023 * brightness / 100, 0);
    }
};

Backlight* backlight = nullptr;

class DeskDisplay final : public SpiLcdDisplay {
public:
    DeskDisplay(esp_lcd_panel_io_handle_t io, esp_lcd_panel_handle_t panel)
        : SpiLcdDisplay(io, panel, kWidth, kHeight, 0, 20, false, false, false) {}

    bool SetEmotion(const char* emotion) override {
        return XiaokouPublishDeskEmotion(emotion) || SpiLcdDisplay::SetEmotion(emotion);
    }

    void SetupUI() override {
        if (view_created_) {
            return;
        }
        SpiLcdDisplay::SetupUI();
        if (!display_ || !Lock(1000)) {
            return;
        }

        auto* layer = lv_display_get_layer_top(display_);
        pixels_ = static_cast<uint32_t*>(heap_caps_calloc(
            kFaceWidth * kFaceHeight, sizeof(uint32_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        if (pixels_) {
            face_ = lv_canvas_create(layer);
            lv_canvas_set_buffer(face_, pixels_, kFaceWidth, kFaceHeight, LV_COLOR_FORMAT_ARGB8888);
            lv_obj_set_pos(face_, 0, 0);
            lv_obj_set_style_transform_scale_x(face_, 512, 0);
            lv_obj_set_style_transform_scale_y(face_, 512, 0);
        }
        view_.mount(layer, 0, 0, kWidth, &font_noto_sans_basic_20_4, &BUILTIN_TEXT_FONT,
                    XiaokouAppsControl, XiaokouAppsSwipe);
        view_created_ = true;
        lv_timer_create(
            [](lv_timer_t* timer) {
                static_cast<DeskDisplay*>(lv_timer_get_user_data(timer))->update();
            },
            40, this);

        setup_touch();
        update();
        Unlock();
    }

private:
    void setup_touch() {
        auto bus = XiaokouPeripheralI2c();
        if (!bus || i2c_master_probe(bus, ESP_LCD_TOUCH_IO_I2C_CST816S_ADDRESS, 30) != ESP_OK) {
            ESP_LOGW(kTag, "CST816T absent; MCP and console controls still available");
            return;
        }
        esp_lcd_panel_io_i2c_config_t config{};
        config.dev_addr = ESP_LCD_TOUCH_IO_I2C_CST816S_ADDRESS;
        config.scl_speed_hz = 100'000;
        config.control_phase_bytes = 1;
        config.lcd_cmd_bits = 8;
        config.flags.disable_control_phase = 1;
        esp_lcd_panel_io_handle_t io = nullptr;
        if (esp_lcd_new_panel_io_i2c(bus, &config, &io) != ESP_OK) {
            ESP_LOGW(kTag, "Could not attach touch I2C");
            return;
        }
        esp_lcd_touch_config_t touch{};
        touch.x_max = kWidth;
        touch.y_max = kHeight;
        touch.rst_gpio_num = GPIO_NUM_NC;  // Shared reset was pulsed by the panel driver.
        touch.int_gpio_num = kTouchInterrupt;
        esp_lcd_touch_handle_t handle = nullptr;
        if (esp_lcd_touch_new_i2c_cst816s(io, &touch, &handle) != ESP_OK) {
            esp_lcd_panel_io_del(io);
            ESP_LOGW(kTag, "CST816T initialization failed");
            return;
        }
        const lvgl_port_touch_cfg_t touch_cfg{.disp = display_, .handle = handle};
        if (!lvgl_port_add_touch(&touch_cfg)) {
            esp_lcd_touch_del(handle);
            esp_lcd_panel_io_del(io);
            ESP_LOGW(kTag, "Could not register the touch input with LVGL");
        }
    }

    void update() {
        const auto state = Application::GetInstance().GetDeviceState();
        const bool provisioning = state == kDeviceStateWifiConfiguring;
        const bool visible = state == kDeviceStateIdle || state == kDeviceStateListening ||
                             state == kDeviceStateSpeaking || state == kDeviceStateNotifying ||
                             provisioning;
        auto* theme = static_cast<LvglTheme*>(current_theme_);
        if (theme) {
            auto font = theme->text_font();
            if (font && font != data_font_) {
                view_.set_data_font(font->font());
                data_font_ = std::move(font);
            }
        }
        XiaokouAppsUpdateView(view_, visible);
        if (!face_) {
            return;
        }
        if (visible && !provisioning && XiaokouAppsShowFace()) {
            xk::face::FaceFrame frame{};
            XiaokouGetFaceFrame(frame);
            xk::face::render_face(frame, pixels_, kFaceWidth, kFaceHeight);
            lv_obj_remove_flag(face_, LV_OBJ_FLAG_HIDDEN);
            lv_obj_invalidate(face_);
        } else {
            lv_obj_add_flag(face_, LV_OBJ_FLAG_HIDDEN);
        }
    }

    xk::apps::DeskView view_;
    std::shared_ptr<LvglFont> data_font_;
    bool view_created_{false};
    lv_obj_t* face_{nullptr};
    uint32_t* pixels_{nullptr};
};

}  // namespace

Display* XiaokouTryCreateDeskDisplay() {
    spi_bus_config_t spi{};
    spi.sclk_io_num = kLcdClock;
    spi.mosi_io_num = kLcdMosi;
    spi.miso_io_num = GPIO_NUM_NC;
    spi.quadwp_io_num = GPIO_NUM_NC;
    spi.quadhd_io_num = GPIO_NUM_NC;
    spi.max_transfer_sz = kWidth * 20 * sizeof(uint16_t);
    if (spi_bus_initialize(SPI2_HOST, &spi, SPI_DMA_CH_AUTO) != ESP_OK) {
        ESP_LOGW(kTag, "SPI2 unavailable");
        return nullptr;
    }
    esp_lcd_panel_io_spi_config_t setup{};
    setup.dc_gpio_num = kLcdDc;
    setup.cs_gpio_num = kLcdCs;
    setup.pclk_hz = 40'000'000;
    setup.trans_queue_depth = 3;
    setup.lcd_cmd_bits = 8;
    setup.lcd_param_bits = 8;
    esp_lcd_panel_io_handle_t io = nullptr;
    esp_lcd_panel_handle_t panel = nullptr;
    esp_lcd_panel_dev_config_t device{};
    device.reset_gpio_num = kLcdReset;
    device.rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB;
    device.bits_per_pixel = 16;
    if (esp_lcd_new_panel_io_spi(SPI2_HOST, &setup, &io) != ESP_OK ||
        esp_lcd_new_panel_st7789(io, &device, &panel) != ESP_OK ||
        esp_lcd_panel_reset(panel) != ESP_OK || esp_lcd_panel_init(panel) != ESP_OK ||
        esp_lcd_panel_invert_color(panel, true) != ESP_OK) {
        if (panel) {
            esp_lcd_panel_del(panel);
        }
        if (io) {
            esp_lcd_panel_io_del(io);
        }
        spi_bus_free(SPI2_HOST);
        ESP_LOGW(kTag, "ST7789 initialization failed");
        return nullptr;
    }
    auto* display = new DeskDisplay(io, panel);
    static DeskBacklight pwm;
    if (pwm.init()) {
        backlight = &pwm;
        backlight->RestoreBrightness();
    }
    return display;
}

Backlight* XiaokouDeskBacklight() { return backlight; }

#else

Display* XiaokouTryCreateDeskDisplay() { return nullptr; }

Backlight* XiaokouDeskBacklight() { return nullptr; }

#endif

bool XiaokouPublishDeskEmotion(const char* emotion) {
    if (!emotion || emotion[0] == '\0') {
        return false;
    }
    const auto state = Application::GetInstance().GetDeviceState();
    if (state == kDeviceStateWifiConfiguring || state == kDeviceStateActivating ||
        state == kDeviceStateStarting) {
        return false;
    }
    xk::face::Expression expression{};
    if (!xk::llm_emotion_from_tag(emotion, expression) ||
        (std::strcmp(emotion, "neutral") == 0 && state != kDeviceStateSpeaking)) {
        return false;
    }
    XiaokouEventBus().publish(xk::Event::llm_emotion(
        expression, 1.0f, static_cast<uint32_t>(esp_timer_get_time() / 1000)));
    return true;
}
