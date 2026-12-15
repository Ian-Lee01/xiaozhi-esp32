#pragma once

#include <cstddef>
#include <cstdint>

#include "xiaokou_core/apps/desk_apps.h"

namespace xk::apps {
class DeskView;
}

void StartXiaokouApps();
void XiaokouAppsNetwork(bool online);
void XiaokouAppsControl(xk::apps::Control control);
void XiaokouAppsSwipe(int dx, int dy, int y, int height, int width);
bool XiaokouAppsUpdateView(xk::apps::DeskView& view, bool visible, bool& banner);
bool XiaokouAppsShowFace();

void XiaokouAppsPcm(const int16_t* samples, size_t count, bool playback);
bool XiaokouAppsDancing();
bool XiaokouAppsDnd();
bool XiaokouAppsFocusing();
const char* XiaokouAppsActiveId();

void XiaokouSetMicMuted(bool muted);
bool XiaokouMicMuted();
bool XiaokouCodecPlaySpeech(const uint8_t* data, size_t size, bool timer_prompt);
