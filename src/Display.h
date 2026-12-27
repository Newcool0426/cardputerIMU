#pragma once

#include <cstdint>

class Display {
public:
    static void begin();
    static void clear();

    static void drawCalibrating(int percent, const char* msg);
    static void drawProcessing(const char* msg);
    static void drawIdle(bool imuOk, bool sdOk, int fileCount, float batteryV,
                         const char* modeName, const char* lastSaved = nullptr);
    static void drawRecording(const float* xs, const float* ys, const float* zs, int count,
                              float yaw, float pitch, const float range[6],
                              int elapsedSec, const char* modeTag, const char* status,
                              int steps, float distM);
    static void drawPlayback(const float* xs, const float* ys, const float* zs, int count,
                             int currentIdx, float yaw, float pitch, const float range[6],
                             float curSec, float totalSec, const char* tag,
                             float distM, int steps);
    static void drawFileList(const char* const* names, int count, int selection);
    static void drawError(const char* msg);
};
