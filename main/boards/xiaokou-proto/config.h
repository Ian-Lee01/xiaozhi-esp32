#ifndef XIAOKOU_PROTO_CONFIG_H
#define XIAOKOU_PROTO_CONFIG_H

#include <driver/gpio.h>

inline constexpr int kMicSampleRate = 16000;
// The MAX98357A supports a 48 kHz LRCLK; the audio service resamples cloud audio.
inline constexpr int kSpeakerSampleRate = 48000;
inline constexpr gpio_num_t kMicWs = GPIO_NUM_4;
inline constexpr gpio_num_t kMicSck = GPIO_NUM_5;
inline constexpr gpio_num_t kMicData = GPIO_NUM_6;
inline constexpr gpio_num_t kSpeakerData = GPIO_NUM_7;
inline constexpr gpio_num_t kSpeakerBclk = GPIO_NUM_15;
inline constexpr gpio_num_t kSpeakerLrc = GPIO_NUM_16;
inline constexpr gpio_num_t kBootButton = GPIO_NUM_0;
inline constexpr gpio_num_t kMuteButton = GPIO_NUM_3;

// M3-A 双臂 MG90S（LEDC 50Hz PWM，见 docs/08-面包板接线指南.md 阶段 5）
inline constexpr gpio_num_t kArmLeftPwm = GPIO_NUM_47;
inline constexpr gpio_num_t kArmRightPwm = GPIO_NUM_46;

// M3-B 头部 2×SCS0009（UART1 单总线，经 FE-URT-2 转接板，见 docs/08 阶段 6）
inline constexpr gpio_num_t kScsTx = GPIO_NUM_42;
inline constexpr gpio_num_t kScsRx = GPIO_NUM_40;
inline constexpr int kScsBaudRate = 1000000;

inline constexpr gpio_num_t kRadarRx = GPIO_NUM_41;
inline constexpr gpio_num_t kSensorSda = GPIO_NUM_17;
inline constexpr gpio_num_t kSensorScl = GPIO_NUM_18;
inline constexpr gpio_num_t kImuInt = GPIO_NUM_39;
inline constexpr gpio_num_t kTouchHead = GPIO_NUM_1;
inline constexpr gpio_num_t kTouchBack = GPIO_NUM_2;
inline constexpr gpio_num_t kTouchChin = GPIO_NUM_14;
inline constexpr gpio_num_t kAmbientLed = GPIO_NUM_48;
inline constexpr gpio_num_t kVibrationPwm = GPIO_NUM_8;

inline constexpr gpio_num_t kLcdDc = GPIO_NUM_9;
inline constexpr gpio_num_t kLcdCs = GPIO_NUM_10;
inline constexpr gpio_num_t kLcdData = GPIO_NUM_11;
inline constexpr gpio_num_t kLcdClock = GPIO_NUM_12;
inline constexpr gpio_num_t kLcdReset = GPIO_NUM_13;
inline constexpr gpio_num_t kLcdBacklight = GPIO_NUM_21;
inline constexpr gpio_num_t kTouchIrq = GPIO_NUM_38;

#endif
