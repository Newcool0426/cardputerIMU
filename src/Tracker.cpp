#include "Tracker.h"
#include <M5Cardputer.h>

Tracker::Tracker() {}

void Tracker::begin() { reset(); }

void Tracker::reset() {
    madgwick = MadgwickFilter{};
    position = {0, 0, 0};
    velocity = {0, 0, 0};
    historyCount = 0;
    totalSamples = 0;
    minBound = {0, 0, 0};
    maxBound = {0, 0, 0};
    stationary = false;
    stationaryFrames = 0;
    for (int i = 0; i < 3; i++) {
        accelLpf[i] = 0;
    }
}

void Tracker::setGyroBias(float bx, float by, float bz) {
    gyroBias[0] = bx; gyroBias[1] = by; gyroBias[2] = bz;
}

void Tracker::setBeta(float b) { madgwick.beta = b; }

void Tracker::MadgwickFilter::update(float gx, float gy, float gz,
                                       float ax, float ay, float az, float dt) {
    float norm = sqrtf(ax*ax + ay*ay + az*az);
    if (norm < 0.001f) return;
    float invNorm = 1.0f / norm;
    ax *= invNorm; ay *= invNorm; az *= invNorm;

    float q0q1 = q0 * q1, q0q2 = q0 * q2, q0q3 = q0 * q3;
    float q1q2 = q1 * q2, q1q3 = q1 * q3, q2q3 = q2 * q3;
    float q1q1 = q1 * q1, q2q2 = q2 * q2, q3q3 = q3 * q3;

    float f1 = 2.0f * (q1q3 - q0q2) - ax;
    float f2 = 2.0f * (q0q1 + q2q3) - ay;
    float f3 = 2.0f * (0.5f - q1q1 - q2q2) - az;

    float j11 = -2.0f * q2, j12 = 2.0f * q3, j13 = -2.0f * q0, j14 = 2.0f * q1;
    float j21 = 2.0f * q1, j22 = 2.0f * q0, j23 = 2.0f * q3, j24 = 2.0f * q2;
    float j31 = 0.0f,    j32 = -4.0f * q1, j33 = -4.0f * q2, j34 = 0.0f;

    float s1 = j11*f1 + j21*f2 + j31*f3;
    float s2 = j12*f1 + j22*f2 + j32*f3;
    float s3 = j13*f1 + j23*f2 + j33*f3;
    float s4 = j14*f1 + j24*f2 + j34*f3;

    norm = sqrtf(s1*s1 + s2*s2 + s3*s3 + s4*s4);
    if (norm > 0.001f) {
        invNorm = 1.0f / norm;
        s1 *= invNorm; s2 *= invNorm; s3 *= invNorm; s4 *= invNorm;
    }

    float qDot1 = 0.5f * (-q1*gx - q2*gy - q3*gz) - beta * s1;
    float qDot2 = 0.5f * ( q0*gx + q2*gz - q3*gy) - beta * s2;
    float qDot3 = 0.5f * ( q0*gy - q1*gz + q3*gx) - beta * s3;
    float qDot4 = 0.5f * ( q0*gz + q1*gy - q2*gx) - beta * s4;

    q0 += qDot1 * dt;
    q1 += qDot2 * dt;
    q2 += qDot3 * dt;
    q3 += qDot4 * dt;

    norm = sqrtf(q0*q0 + q1*q1 + q2*q2 + q3*q3);
    if (norm > 0.001f) {
        invNorm = 1.0f / norm;
        q0 *= invNorm; q1 *= invNorm; q2 *= invNorm; q3 *= invNorm;
    }
}

bool Tracker::isStationary() const { return stationary; }

void Tracker::update(float ax, float ay, float az,
                      float gx, float gy, float gz, float dt) {
    gx -= gyroBias[0];
    gy -= gyroBias[1];
    gz -= gyroBias[2];

    float accelNorm = sqrtf(ax*ax + ay*ay + az*az);
    float gyroNorm = sqrtf(gx*gx + gy*gy + gz*gz);

    bool still = (fabsf(accelNorm - 1.0f) < 0.15f) && (gyroNorm < 5.0f);
    if (still) {
        stationaryFrames++;
        if (stationaryFrames > 10) {
            stationary = true;
            velocity = {0, 0, 0};
        }
    } else {
        stationaryFrames = 0;
        stationary = false;
    }

    float gxRad = gx * 0.017453293f;
    float gyRad = gy * 0.017453293f;
    float gzRad = gz * 0.017453293f;

    madgwick.update(gxRad, gyRad, gzRad, ax, ay, az, dt);

    float q0 = madgwick.q0, q1 = madgwick.q1;
    float q2 = madgwick.q2, q3 = madgwick.q3;

    float axWorld = (q0*q0 + q1*q1 - q2*q2 - q3*q3) * ax
                  + 2.0f*(q1*q2 - q0*q3) * ay
                  + 2.0f*(q1*q3 + q0*q2) * az;

    float ayWorld = 2.0f*(q1*q2 + q0*q3) * ax
                  + (q0*q0 - q1*q1 + q2*q2 - q3*q3) * ay
                  + 2.0f*(q2*q3 - q0*q1) * az;

    float azWorld = 2.0f*(q1*q3 - q0*q2) * ax
                  + 2.0f*(q2*q3 + q0*q1) * ay
                  + (q0*q0 - q1*q1 - q2*q2 + q3*q3) * az;

    const float G = 9.80665f;
    axWorld *= G;
    ayWorld *= G;
    azWorld *= G;
    azWorld -= G;

    for (int i = 0; i < 3; i++) {
        float* w = (i == 0) ? &axWorld : (i == 1) ? &ayWorld : &azWorld;
        accelLpf[i] += accelHpfAlpha * (*w - accelLpf[i]);
        *w -= accelLpf[i];
    }

    if (!stationary) {
        velocity.x += axWorld * dt;
        velocity.y += ayWorld * dt;
        velocity.z += azWorld * dt;
    }

    position.x += velocity.x * dt;
    position.y += velocity.y * dt;
    position.z += velocity.z * dt;

    if (historyCount < MAX_HISTORY) {
        history[historyCount] = position;
        historyCount++;
    }
    totalSamples++;

    if (position.x < minBound.x) minBound.x = position.x;
    if (position.y < minBound.y) minBound.y = position.y;
    if (position.z < minBound.z) minBound.z = position.z;
    if (position.x > maxBound.x) maxBound.x = position.x;
    if (position.y > maxBound.y) maxBound.y = position.y;
    if (position.z > maxBound.z) maxBound.z = position.z;
}

Tracker::Point3D Tracker::getPosition() const { return position; }
const Tracker::Point3D* Tracker::getHistory() const { return history; }
int Tracker::getHistoryCount() const { return historyCount; }
Tracker::Point3D Tracker::getMinBounds() const { return minBound; }
Tracker::Point3D Tracker::getMaxBounds() const { return maxBound; }
