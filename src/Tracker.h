#pragma once

#include <cstdint>
#include <cmath>

class Tracker {
public:
    struct Point3D {
        float x, y, z;
    };

    Tracker();
    void begin();
    void reset();

    void setGyroBias(float bx, float by, float bz);
    void setBeta(float b);

    void update(float ax, float ay, float az, float gx, float gy, float gz, float dt);

    bool isStationary() const;
    Point3D getPosition() const;
    const Point3D* getHistory() const;
    int getHistoryCount() const;
    Point3D getMinBounds() const;
    Point3D getMaxBounds() const;

    static constexpr int MAX_HISTORY = 6000;

private:
    struct MadgwickFilter {
        float q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f;
        float beta = 0.3f;
        void update(float gx, float gy, float gz, float ax, float ay, float az, float dt);
    };

    MadgwickFilter madgwick;
    Point3D position{};
    Point3D velocity{};
    Point3D history[MAX_HISTORY];
    int historyCount = 0;
    int totalSamples = 0;
    Point3D minBound{}, maxBound{};
    float gyroBias[3]{};

    float accelLpf[3]{};
    float accelHpfAlpha = 0.1f;

    bool stationary = false;
    int stationaryFrames = 0;
};
