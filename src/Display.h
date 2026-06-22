#pragma once

#include <cstdint>

class Display {
public:
    static void begin();
    static void clear();

    static void drawIdle(bool recordingAvailable, int fileCount, float batteryV);
    static void drawRecording(const float* xs, const float* ys, const float* zs, int count,
                              int currentIdx, float yaw, float pitch,
                              const float range[6], int totalSamples, const char* status);
    static void drawPlayback(const float* xs, const float* ys, const float* zs, int count,
                             int currentIdx, float yaw, float pitch,
                             const float range[6], int frame, int total, const char* status);
    static void drawFileList(const char* const* names, int count, int selection);
    static void drawError(const char* msg);
};
