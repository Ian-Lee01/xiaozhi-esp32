#pragma once

class Backlight;
class Display;

// A display is optional on the original no-screen prototype.
Display* XiaokouTryCreateDeskDisplay();
Backlight* XiaokouDeskBacklight();
bool XiaokouPublishDeskEmotion(const char* emotion);
