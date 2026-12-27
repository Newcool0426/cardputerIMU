#pragma once

#include <cstdint>
#include "Tracker.h"

class PostProcessor {
public:
    struct RawSample {
        float dt;
        float ax, ay, az;
        float gx, gy, gz;
    };

    struct Options {
        Tracker::Mode mode = Tracker::Mode::PDR;
        bool loopClosure = false;
        float initGRef = 1.0f;
        float initGyroBias[3] = {0.0f, 0.0f, 0.0f};
    };

    struct Result {
        float* x = nullptr;
        float* y = nullptr;
        float* z = nullptr;
        float* t = nullptr;
        int count = 0;
        int stepCount = 0;
        float totalDistance = 0.0f;
        float totalDuration = 0.0f;
        float bounds[6] = {0, 0, 0, 0, 0, 0};

        void release();
    };

    // Process an array of raw IMU samples and output an optimized trajectory
    // (downsampled cleanly to at most maxOutPoints for fast rendering).
    static bool process(const RawSample* samples, int sampleCount,
                        const Options& opts, Result& out,
                        int maxOutPoints = 3000);

    // Helper allocation routines (uses PSRAM on ESP32-S3 when available)
    static void* allocMem(size_t bytes);
    static void freeMem(void* ptr);
};
