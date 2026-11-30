#pragma once
#include <Arduino.h>

// Called by the existing USB decoder. Axes: right/up positive, normalized -1..1.
void armPublishGamepad(float lx, float ly, float ry, bool up, bool down,
                       bool a, bool home, bool b = false);
void armGamepadDisconnected();
void armBegin();
void armTick();
