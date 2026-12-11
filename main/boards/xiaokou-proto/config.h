#ifndef XIAOKOU_PROTO_CONFIG_H
#define XIAOKOU_PROTO_CONFIG_H

#include <driver/gpio.h>

inline constexpr int kMicSampleRate = 16000;
inline constexpr int kSpeakerSampleRate = 24000;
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

#endif
