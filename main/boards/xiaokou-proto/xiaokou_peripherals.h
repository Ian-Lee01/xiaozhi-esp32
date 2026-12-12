#pragma once

#include <array>
#include <cstddef>

#include <esp_err.h>

#include "xiaokou_core/audio/doa.h"

struct XiaokouStereoFrame {
    std::array<int16_t, xk::audio::DoaEstimator::kFrames> left;
    std::array<int16_t, xk::audio::DoaEstimator::kFrames> right;
    int64_t captured_us{};
};

void XiaokouSubmitStereo(const XiaokouStereoFrame& frame);
void XiaokouClearDoa();

// Start the board's sensor task and register commands on the shared console.
void StartXiaokouPeripherals();

// M3-B: route an expression request (ASCII id, e.g. "angry") to the vector face engine.
// Thread-safe: the request is consumed by the peripheral task, which owns the FaceEngine.
void XiaokouRequestFaceExpression(const char* expression_id);

// Copy the latest applied face expression id (ASCII) into out; returns false if unknown.
bool XiaokouGetFaceExpression(char* out, size_t capacity);

// `audio tone16` 的备用输出格式自检（16-bit 立体声 48 kHz，直接写 I2S）。
esp_err_t XiaokouAudioTone16Bit(int freq_hz, int duration_ms, int volume);
