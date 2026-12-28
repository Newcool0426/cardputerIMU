#pragma once

#include <cstdint>
#include <cmath>

class Tracker {
public:
    enum class Mode : uint8_t {
        PDR = 0, // Pedestrian / Handheld Patrol Dead Reckoning
        INS = 1  // Free 3D Inertial Tracking with ZUPT
    };

    struct Point3D {
        float x, y, z;
    };

    struct Quaternion {
        float q0, q1, q2, q3;
    };

    static constexpr int MAX_HISTORY = 2000;

    Tracker();
    void begin();
    void reset();

    void setMode(Mode m);
    Mode getMode() const;

    void setGyroBias(float bx, float by, float bz);
    void setCalibration(float bx, float by, float bz, float gRef);
    void getGyroBias(float& bx, float& by, float& bz) const;
    float getGravityRef() const;

    // Align initial orientation immediately to the measured resting gravity vector
    void alignOrientation(float ax, float ay, float az);

    // Update tracker with raw IMU sample (accel in g, gyro in deg/s, dt in seconds)
    void update(float ax, float ay, float az, float gx, float gy, float gz, float dt);

    bool isStationary() const;
    Point3D getPosition() const;
    Quaternion getQuaternion() const;
    float getHeadingRad() const;
    int getStepCount() const;
    float getTotalDistance() const;

    const float* getHistoryX() const;
    const float* getHistoryY() const;
    const float* getHistoryZ() const;
    int getHistoryCount() const;
    void getBounds(float range[6]) const;

private:
    static constexpr int STAT_WIN = 20; // 0.2s at 100Hz

    struct MahonyAHRS {
        float q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f;
        float intEx = 0.0f, intEy = 0.0f, intEz = 0.0f;

        void reset();
        void alignToAccel(float ax, float ay, float az);
        void update(float gxRad, float gyRad, float gzRad,
                    float ax, float ay, float az,
                    float gRef, bool isStill, float dt);
    };

    enum class StepState : uint8_t {
        SEEK_PEAK,
        SEEK_VALLEY
    };

    void updateStationary(float aNormG, float gyroMagDeg);
    void updatePDR(float azWorld, float dt);
    void updateINS(float axWorld, float ayWorld, float azWorld, float dt);
    void appendHistory(float x, float y, float z, float t);
    void recomputeBounds();
    void applyRetroactiveZUPT(float vxErr, float vyErr, float vzErr);

    Mode mode = Mode::PDR;
    MahonyAHRS ahrs;
    bool orientationInitialized = false;

    // Calibration parameters
    float gyroBias[3] = {0.0f, 0.0f, 0.0f};
    float gRef = 1.0f;

    // Stationary detection sliding window
    float winAcc[STAT_WIN] = {};
    float winGyro[STAT_WIN] = {};
    int winIdx = 0;
    int winCount = 0;
    bool stationary = false;
    bool prevStationary = false;
    int stationaryFrames = 0;

    // Kinematics state
    Point3D position = {0.0f, 0.0f, 0.0f};
    Point3D velocity = {0.0f, 0.0f, 0.0f};
    Point3D prevAccelWorld = {0.0f, 0.0f, 0.0f};
    Point3D filtAccelWorld = {0.0f, 0.0f, 0.0f};
    float elapsedTime = 0.0f;
    float headingRad = 0.0f;
    float prevWzWorld = 0.0f;

    // PDR step detector state
    StepState stepState = StepState::SEEK_PEAK;
    float azLpf1 = 0.0f;
    float azLpf2 = 0.0f;
    float azDc = 0.0f;
    float curPeak = 0.0f;
    float curValley = 0.0f;
    float peakTime = 0.0f;
    float peakHeading = 0.0f;
    float lastStepTime = -10.0f;
    float pdrTargetX = 0.0f;
    float pdrTargetY = 0.0f;
    float pdrVelZ = 0.0f;
    int stepCount = 0;
    float totalDistance = 0.0f;

    // INS segment tracking for retroactive ZUPT drift removal
    int segStartHistIdx = 0;
    float segStartTime = 0.0f;
    bool inMotionSeg = false;

    // Compact trajectory history for live 3D display
    float histX[MAX_HISTORY];
    float histY[MAX_HISTORY];
    float histZ[MAX_HISTORY];
    float histT[MAX_HISTORY];
    int histCount = 0;
    float lastHistTime = -10.0f;
    Point3D lastHistPos = {0.0f, 0.0f, 0.0f};
    float bounds[6] = {0, 0, 0, 0, 0, 0};
};
