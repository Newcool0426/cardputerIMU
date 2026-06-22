#pragma once

#include <cstdint>

class Display {
public:
    static void begin();
    static void clear();

    static void drawIdle(bool imuOk, bool sdOk, int fileCount, float batteryV);
    static void drawRecording(const float* pathX, const float* pathY, const float* pathZ,
                              int count, int elapsedSec,
                              float minX, float maxX, float minY, float maxY,
                              float minZ, float maxZ);
    static void drawPlayback(const float* pathX, const float* pathY, const float* pathZ,
                             int count, int currentIdx, int elapsedSec,
                             float minX, float maxX, float minY, float maxY,
                             float minZ, float maxZ);
    static void drawFileList(const char* const* names, int count, int selection);
    static void drawError(const char* msg);
};
