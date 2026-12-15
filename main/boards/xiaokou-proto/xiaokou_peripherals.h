#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include <esp_err.h>

#include "xiaokou_core/audio/doa.h"
#include "xiaokou_core/face/face_types.h"
#include "xiaokou_core/hal/hal_types.h"

struct XiaokouStereoFrame {
    std::array<int16_t, xk::audio::DoaEstimator::kFrames> left;
    std::array<int16_t, xk::audio::DoaEstimator::kFrames> right;
    int64_t captured_us{};
};

void XiaokouSubmitStereo(const XiaokouStereoFrame& frame);
void XiaokouClearDoa();

struct XiaokouSensorSummary {
    bool radar_present{false};
    float radar_distance_m{0.0f};
    bool aht_valid{false};
    float temp_c{0.0f};
    float rh_pct{0.0f};
    bool light_valid{false};
    float lux{0.0f};
};

// Start the board's sensor task and register commands on the shared console.
void StartXiaokouPeripherals();
void XiaokouGlanceForApp(bool notification);

// M3-B: route an expression request (ASCII id, e.g. "angry") to the vector face engine.
// Thread-safe: the request is consumed by the peripheral task, which owns the FaceEngine.
void XiaokouRequestFaceExpression(const char* expression_id);

// M5: explicit manual expression override (holds for hold_ms against background brain updates).
void XiaokouSetManualFaceExpression(const char* expression_id, uint32_t hold_ms = 4000);

// M5: apply continuous face / LED / vibe state from PetBrain (yields to manual test windows).
void XiaokouApplyBrainFace(xk::face::Expression expr, bool has_overlay_override,
                           xk::face::Overlay overlay_override, float overlay_level, float gaze_x,
                           float gaze_y, float audio_level, float breath_level, bool trigger_blink);
void XiaokouApplyBrainLed(const xk::hal::Rgb8* pixels, int count);
void XiaokouApplyBrainVibe(float strength);

// Copy the latest applied face expression id (ASCII) into out; returns false if unknown.
bool XiaokouGetFaceExpression(char* out, size_t capacity);

// Copy latest sensor summary for MCP `self.robot.get_status`.
void XiaokouGetSensorSummary(XiaokouSensorSummary& out);

// `audio tone16` 的备用输出格式自检（16-bit 立体声 48 kHz，直接写 I2S）。
esp_err_t XiaokouAudioTone16Bit(int freq_hz, int duration_ms, int volume);
