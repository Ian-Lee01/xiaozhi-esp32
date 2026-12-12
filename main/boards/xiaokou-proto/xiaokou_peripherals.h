#pragma once

#include <esp_err.h>

// Start the board's sensor task and register commands on the shared console.
void StartXiaokouPeripherals();

// `audio tone16` 的备用输出格式自检（16-bit 立体声 48 kHz，直接写 I2S）。
esp_err_t XiaokouAudioTone16Bit(int freq_hz, int duration_ms, int volume);
