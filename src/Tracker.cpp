#include "Tracker.h"
#include <cstring>

namespace {
constexpr float G_STD = 9.80665f;
constexpr float DEG2RAD = 0.017453292519943295f;
constexpr float PI_F = 3.14159265358979323846f;

inline float clampf(float v, float lo, float hi) {
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

inline float softDeadzone(float v, float dz) {
    if (v > dz) return v - dz;
    if (v < -dz) return v + dz;
    return 0.0f;
}
} // namespace

// ---------------------------------------------------------------------------
// MahonyAHRS
// ---------------------------------------------------------------------------

void Tracker::MahonyAHRS::reset() {
    q0 = 1.0f; q1 = 0.0f; q2 = 0.0f; q3 = 0.0f;
    intEx = 0.0f; intEy = 0.0f; intEz = 0.0f;
}

void Tracker::MahonyAHRS::alignToAccel(float ax, float ay, float az) {
    float norm = sqrtf(ax * ax + ay * ay + az * az);
    if (norm < 1e-4f) {
        reset();
        return;
    }
    ax /= norm;
    ay /= norm;
    az /= norm;

    // Compute Roll (phi) and Pitch (theta) with Yaw = 0 so R(q) * a_hat = (0, 0, 1)
    float yz = sqrtf(ay * ay + az * az);
    float phi = (yz > 1e-5f) ? atan2f(ay, az) : 0.0f;
    float theta = atan2f(-ax, yz);

    float cp = cosf(phi * 0.5f);
    float sp = sinf(phi * 0.5f);
    float ct = cosf(theta * 0.5f);
    float st = sinf(theta * 0.5f);

    // q = q_y(theta) * q_x(phi)
    q0 = ct * cp;
    q1 = ct * sp;
    q2 = st * cp;
    q3 = -st * sp;

    float qn = sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    if (qn > 1e-6f) {
        float inv = 1.0f / qn;
        q0 *= inv; q1 *= inv; q2 *= inv; q3 *= inv;
    }
    intEx = 0.0f; intEy = 0.0f; intEz = 0.0f;
}

void Tracker::MahonyAHRS::update(float gxRad, float gyRad, float gzRad,
                                 float ax, float ay, float az,
                                 float gRef, bool isStill, float dt) {
    float aNorm = sqrtf(ax * ax + ay * ay + az * az);
    if (aNorm > 1e-4f && gRef > 0.5f) {
        float aDev = fabsf((aNorm / gRef) - 1.0f);

        // Adaptive accel trust weight: suppress tilt corruption during strong dynamic accel
        float kp = 0.0f;
        float ki = 0.0f;
        if (isStill) {
            kp = 1.5f;
            ki = 0.04f;
        } else if (aDev < 0.08f) {
            kp = 0.55f;
            ki = 0.015f;
        } else if (aDev < 0.35f) {
            float w = 1.0f - (aDev - 0.08f) / 0.27f;
            kp = 0.55f * w;
            ki = 0.015f * w;
        }

        if (kp > 0.0f) {
            float invA = 1.0f / aNorm;
            float anx = ax * invA;
            float any = ay * invA;
            float anz = az * invA;

            // Estimated world +Z direction expressed in body frame: R(q)^T * [0, 0, 1]^T
            float vx = 2.0f * (q1 * q3 - q0 * q2);
            float vy = 2.0f * (q2 * q3 + q0 * q1);
            float vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;

            // Error is cross product: a_hat x v_hat
            float ex = any * vz - anz * vy;
            float ey = anz * vx - anx * vz;
            float ez = anx * vy - any * vx;

            intEx = clampf(intEx + ki * ex * dt, -0.05f, 0.05f);
            intEy = clampf(intEy + ki * ey * dt, -0.05f, 0.05f);
            intEz = clampf(intEz + ki * ez * dt, -0.05f, 0.05f);

            gxRad += kp * ex + intEx;
            gyRad += kp * ey + intEy;
            gzRad += kp * ez + intEz;
        }
    }

    // Exact exponential-map quaternion integration: q <- q * exp(0.5 * dt * omega)
    float wMag = sqrtf(gxRad * gxRad + gyRad * gyRad + gzRad * gzRad);
    float halfAngle = 0.5f * wMag * dt;
    float dq0, dq1, dq2, dq3;
    if (wMag > 1e-6f) {
        float s = sinf(halfAngle) / wMag;
        dq0 = cosf(halfAngle);
        dq1 = gxRad * s;
        dq2 = gyRad * s;
        dq3 = gzRad * s;
    } else {
        dq0 = 1.0f;
        dq1 = 0.5f * gxRad * dt;
        dq2 = 0.5f * gyRad * dt;
        dq3 = 0.5f * gzRad * dt;
    }

    float nq0 = q0 * dq0 - q1 * dq1 - q2 * dq2 - q3 * dq3;
    float nq1 = q0 * dq1 + q1 * dq0 + q2 * dq3 - q3 * dq2;
    float nq2 = q0 * dq2 - q1 * dq3 + q2 * dq0 + q3 * dq1;
    float nq3 = q0 * dq3 + q1 * dq2 - q2 * dq1 + q3 * dq0;

    float qn = sqrtf(nq0 * nq0 + nq1 * nq1 + nq2 * nq2 + nq3 * nq3);
    if (qn > 1e-6f) {
        float invQ = 1.0f / qn;
        q0 = nq0 * invQ;
        q1 = nq1 * invQ;
        q2 = nq2 * invQ;
        q3 = nq3 * invQ;
    }
}

// ---------------------------------------------------------------------------
// Tracker
// ---------------------------------------------------------------------------

Tracker::Tracker() {
    reset();
}

void Tracker::begin() {
    reset();
}

void Tracker::reset() {
    ahrs.reset();
    orientationInitialized = false;

    memset(winAcc, 0, sizeof(winAcc));
    memset(winGyro, 0, sizeof(winGyro));
    winIdx = 0;
    winCount = 0;
    stationary = false;
    prevStationary = false;
    stationaryFrames = 0;

    position = {0.0f, 0.0f, 0.0f};
    velocity = {0.0f, 0.0f, 0.0f};
    prevAccelWorld = {0.0f, 0.0f, 0.0f};
    filtAccelWorld = {0.0f, 0.0f, 0.0f};
    elapsedTime = 0.0f;
    headingRad = 0.0f;
    prevWzWorld = 0.0f;

    stepState = StepState::SEEK_PEAK;
    azLpf1 = 0.0f;
    azLpf2 = 0.0f;
    azDc = 0.0f;
    curPeak = 0.0f;
    curValley = 0.0f;
    peakTime = 0.0f;
    peakHeading = 0.0f;
    lastStepTime = -10.0f;
    pdrTargetX = 0.0f;
    pdrTargetY = 0.0f;
    pdrVelZ = 0.0f;
    stepCount = 0;
    totalDistance = 0.0f;

    segStartHistIdx = 0;
    segStartTime = 0.0f;
    inMotionSeg = false;

    histCount = 0;
    lastHistTime = -10.0f;
    lastHistPos = {0.0f, 0.0f, 0.0f};
    for (int i = 0; i < 6; i++) bounds[i] = 0.0f;

    appendHistory(0.0f, 0.0f, 0.0f, 0.0f);
}

void Tracker::setMode(Mode m) {
    mode = m;
}

Tracker::Mode Tracker::getMode() const {
    return mode;
}

void Tracker::setGyroBias(float bx, float by, float bz) {
    gyroBias[0] = bx;
    gyroBias[1] = by;
    gyroBias[2] = bz;
}

void Tracker::setCalibration(float bx, float by, float bz, float gravityRef) {
    gyroBias[0] = bx;
    gyroBias[1] = by;
    gyroBias[2] = bz;
    if (gravityRef >= 0.85f && gravityRef <= 1.15f) {
        gRef = gravityRef;
    } else {
        gRef = 1.0f;
    }
}

void Tracker::getGyroBias(float& bx, float& by, float& bz) const {
    bx = gyroBias[0];
    by = gyroBias[1];
    bz = gyroBias[2];
}

float Tracker::getGravityRef() const {
    return gRef;
}

void Tracker::alignOrientation(float ax, float ay, float az) {
    ahrs.alignToAccel(ax, ay, az);
    orientationInitialized = true;
}

void Tracker::updateStationary(float aNormG, float gyroMagDeg) {
    winAcc[winIdx] = aNormG;
    winGyro[winIdx] = gyroMagDeg;
    winIdx = (winIdx + 1) % STAT_WIN;
    if (winCount < STAT_WIN) winCount++;

    float sumA = 0.0f, sumG = 0.0f, maxG = 0.0f;
    for (int i = 0; i < winCount; i++) {
        sumA += winAcc[i];
        sumG += winGyro[i];
        if (winGyro[i] > maxG) maxG = winGyro[i];
    }
    float meanA = sumA / (float)winCount;
    float meanG = sumG / (float)winCount;

    float varA = 0.0f;
    for (int i = 0; i < winCount; i++) {
        float d = winAcc[i] - meanA;
        varA += d * d;
    }
    float stdA = sqrtf(varA / (float)winCount);

    prevStationary = stationary;

    if (!stationary) {
        bool stillNow = (winCount >= 10) &&
                        (fabsf(meanA - 1.0f) < 0.045f) &&
                        (stdA < 0.020f) &&
                        (meanG < 2.2f) &&
                        (maxG < 4.5f);
        if (stillNow) {
            stationaryFrames++;
            if (stationaryFrames >= 15) {
                stationary = true;
            }
        } else {
            stationaryFrames = 0;
        }
    } else {
        bool movingNow = (fabsf(aNormG - 1.0f) > 0.065f) ||
                         (stdA > 0.030f) ||
                         (gyroMagDeg > 5.0f);
        if (movingNow) {
            stationary = false;
            stationaryFrames = 0;
        } else {
            stationaryFrames++;
        }
    }
}

void Tracker::update(float ax, float ay, float az,
                     float gx, float gy, float gz, float dt) {
    if (dt <= 0.0f || dt > 0.25f) return;

    if (!orientationInitialized) {
        alignOrientation(ax, ay, az);
    }

    elapsedTime += dt;

    float rawGx = gx, rawGy = gy, rawGz = gz;
    gx -= gyroBias[0];
    gy -= gyroBias[1];
    gz -= gyroBias[2];

    float aNorm = sqrtf(ax * ax + ay * ay + az * az);
    float aNormG = aNorm / gRef;
    float gyroMagDeg = sqrtf(gx * gx + gy * gy + gz * gz);

    updateStationary(aNormG, gyroMagDeg);

    // Online gyro bias & gravity norm tracking during deeply confirmed stationary state
    if (stationary && stationaryFrames > 25) {
        if (gyroMagDeg < 2.5f) {
            const float bgAlpha = 1.0f - expf(-dt / 2.5f);
            gyroBias[0] += bgAlpha * (rawGx - gyroBias[0]);
            gyroBias[1] += bgAlpha * (rawGy - gyroBias[1]);
            gyroBias[2] += bgAlpha * (rawGz - gyroBias[2]);
            gx = rawGx - gyroBias[0];
            gy = rawGy - gyroBias[1];
            gz = rawGz - gyroBias[2];
        }
        if (fabsf(aNorm - gRef) < 0.025f) {
            const float gAlpha = 1.0f - expf(-dt / 10.0f);
            gRef = clampf(gRef + gAlpha * (aNorm - gRef), 0.85f, 1.15f);
        }
    }

    float gxRad = gx * DEG2RAD;
    float gyRad = gy * DEG2RAD;
    float gzRad = gz * DEG2RAD;

    ahrs.update(gxRad, gyRad, gzRad, ax, ay, az, gRef, stationary, dt);

    // Rotate normalized-by-gRef body accel to World frame (World Z = Up)
    float q0 = ahrs.q0, q1 = ahrs.q1, q2 = ahrs.q2, q3 = ahrs.q3;
    float invG = 1.0f / gRef;
    float sax = ax * invG;
    float say = ay * invG;
    float saz = az * invG;

    float r00 = q0 * q0 + q1 * q1 - q2 * q2 - q3 * q3;
    float r01 = 2.0f * (q1 * q2 - q0 * q3);
    float r02 = 2.0f * (q1 * q3 + q0 * q2);

    float r10 = 2.0f * (q1 * q2 + q0 * q3);
    float r11 = q0 * q0 - q1 * q1 + q2 * q2 - q3 * q3;
    float r12 = 2.0f * (q2 * q3 - q0 * q1);

    float r20 = 2.0f * (q1 * q3 - q0 * q2);
    float r21 = 2.0f * (q2 * q3 + q0 * q1);
    float r22 = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;

    float axWorld = (r00 * sax + r01 * say + r02 * saz) * G_STD;
    float ayWorld = (r10 * sax + r11 * say + r12 * saz) * G_STD;
    float azWorld = (r20 * sax + r21 * say + r22 * saz - 1.0f) * G_STD;

    // World vertical angular velocity (yaw rate around true gravity axis)
    float wzWorld = r20 * gxRad + r21 * gyRad + r22 * gzRad;
    if (!stationary) {
        if (fabsf(wzWorld) > 0.005f) { // ~0.3 deg/s noise gate
            headingRad += 0.5f * (prevWzWorld + wzWorld) * dt;
            if (headingRad > PI_F) headingRad -= 2.0f * PI_F;
            if (headingRad < -PI_F) headingRad += 2.0f * PI_F;
        }
        prevWzWorld = wzWorld;
    } else {
        prevWzWorld = 0.0f;
    }

    if (mode == Mode::PDR) {
        updatePDR(azWorld, dt);
    } else {
        updateINS(axWorld, ayWorld, azWorld, dt);
    }

    // Record compact history point when moved >= 3cm or every 0.1s
    float dx = position.x - lastHistPos.x;
    float dy = position.y - lastHistPos.y;
    float dz = position.z - lastHistPos.z;
    float distSq = dx * dx + dy * dy + dz * dz;
    if (distSq >= 0.0009f || (elapsedTime - lastHistTime) >= 0.10f) {
        appendHistory(position.x, position.y, position.z, elapsedTime);
    }
}

void Tracker::updatePDR(float azWorld, float dt) {
    // 2-stage low-pass filter (~3.5 Hz) + slow DC blocker (~0.3 Hz) for gait waveform
    float lpfAlpha = dt / (0.045f + dt);
    azLpf1 += lpfAlpha * (azWorld - azLpf1);
    azLpf2 += lpfAlpha * (azLpf1 - azLpf2);

    float dcAlpha = dt / (0.55f + dt);
    azDc += dcAlpha * (azLpf2 - azDc);
    float azGait = azLpf2 - azDc;

    if (stationary) {
        stepState = StepState::SEEK_PEAK;
        curPeak = 0.0f;
        curValley = 0.0f;
        pdrVelZ = 0.0f;
    } else {
        constexpr float PEAK_THRESH = 0.85f;   // m/s^2
        constexpr float VALLEY_THRESH = -0.50f;
        constexpr float MIN_AMP = 1.55f;       // peak-to-valley m/s^2
        constexpr float MIN_STEP_DT = 0.28f;   // max ~3.5 steps/s

        if (stepState == StepState::SEEK_PEAK) {
            if (azGait > PEAK_THRESH) {
                if (azGait > curPeak) {
                    curPeak = azGait;
                    peakTime = elapsedTime;
                    peakHeading = headingRad;
                }
            } else if (curPeak > PEAK_THRESH && azGait < curPeak - 0.30f) {
                stepState = StepState::SEEK_VALLEY;
                curValley = azGait;
            }
        } else { // SEEK_VALLEY
            if (azGait < curValley) {
                curValley = azGait;
            }
            if ((elapsedTime - peakTime) > 0.60f) {
                // Timed out waiting for valley
                stepState = StepState::SEEK_PEAK;
                curPeak = 0.0f;
                curValley = 0.0f;
            } else if (curValley < VALLEY_THRESH && azGait > curValley + 0.25f) {
                float amp = curPeak - curValley;
                float stepDt = elapsedTime - lastStepTime;
                if (amp >= MIN_AMP && (stepCount == 0 || stepDt >= MIN_STEP_DT)) {
                    // Weinberg empirical step length model
                    float stepLen = 0.48f * powf(amp, 0.25f);
                    stepLen = clampf(stepLen, 0.35f, 1.15f);

                    // Circular average of peakHeading and current headingRad
                    float dH = headingRad - peakHeading;
                    if (dH > PI_F) dH -= 2.0f * PI_F;
                    if (dH < -PI_F) dH += 2.0f * PI_F;
                    float midHeading = peakHeading + 0.5f * dH;

                    pdrTargetX += stepLen * cosf(midHeading);
                    pdrTargetY += stepLen * sinf(midHeading);
                    stepCount++;
                    totalDistance += stepLen;
                    lastStepTime = elapsedTime;
                }
                stepState = StepState::SEEK_PEAK;
                curPeak = 0.0f;
                curValley = 0.0f;
            }
        }

        // Damped vertical Z tracking (shows vertical motion without unbounded drift)
        float azClean = softDeadzone(azWorld, 0.12f);
        pdrVelZ = (pdrVelZ + azClean * dt) * expf(-dt / 0.55f);
        position.z = (position.z + pdrVelZ * dt) * expf(-dt / 6.0f);
    }

    // Smoothly approach PDR target XY so real-time trajectory looks fluid
    float posAlpha = 1.0f - expf(-dt / 0.12f);
    position.x += posAlpha * (pdrTargetX - position.x);
    position.y += posAlpha * (pdrTargetY - position.y);
}

void Tracker::updateINS(float axWorld, float ayWorld, float azWorld, float dt) {
    // Light 15Hz LPF to suppress MEMS white noise without distorting hand motion
    float alpha = dt / (0.0106f + dt);
    filtAccelWorld.x += alpha * (axWorld - filtAccelWorld.x);
    filtAccelWorld.y += alpha * (ayWorld - filtAccelWorld.y);
    filtAccelWorld.z += alpha * (azWorld - filtAccelWorld.z);

    float axC = softDeadzone(filtAccelWorld.x, 0.06f);
    float ayC = softDeadzone(filtAccelWorld.y, 0.06f);
    float azC = softDeadzone(filtAccelWorld.z, 0.06f);

    if (stationary) {
        if (!prevStationary && inMotionSeg) {
            // Segment ended: retroactively remove linear velocity drift across this stroke
            applyRetroactiveZUPT(velocity.x, velocity.y, velocity.z);
            inMotionSeg = false;
        }
        velocity = {0.0f, 0.0f, 0.0f};
        prevAccelWorld = {0.0f, 0.0f, 0.0f};
        return;
    }

    if (!inMotionSeg) {
        inMotionSeg = true;
        segStartHistIdx = (histCount > 0) ? (histCount - 1) : 0;
        segStartTime = elapsedTime;
    }

    // Trapezoidal velocity integration + mild damping for long-duration stability
    Point3D prevVel = velocity;
    float damp = expf(-dt / 4.0f);
    velocity.x = (velocity.x + 0.5f * (prevAccelWorld.x + axC) * dt) * damp;
    velocity.y = (velocity.y + 0.5f * (prevAccelWorld.y + ayC) * dt) * damp;
    velocity.z = (velocity.z + 0.5f * (prevAccelWorld.z + azC) * dt) * damp;

    // Trapezoidal position integration
    float dx = 0.5f * (prevVel.x + velocity.x) * dt;
    float dy = 0.5f * (prevVel.y + velocity.y) * dt;
    float dz = 0.5f * (prevVel.z + velocity.z) * dt;

    position.x += dx;
    position.y += dy;
    position.z += dz;
    totalDistance += sqrtf(dx * dx + dy * dy + dz * dz);

    prevAccelWorld = {axC, ayC, azC};
}

void Tracker::applyRetroactiveZUPT(float vxErr, float vyErr, float vzErr) {
    float segDur = elapsedTime - segStartTime;
    if (segDur < 0.15f || segDur > 15.0f) return;
    if (segStartHistIdx < 0 || segStartHistIdx >= histCount) return;

    // Ensure current endpoint is in history before detrending
    appendHistory(position.x, position.y, position.z, elapsedTime);

    float halfT = 0.5f * segDur;
    for (int i = segStartHistIdx; i < histCount; i++) {
        float u = clampf((histT[i] - segStartTime) / segDur, 0.0f, 1.0f);
        float u2 = u * u;
        histX[i] -= halfT * vxErr * u2;
        histY[i] -= halfT * vyErr * u2;
        histZ[i] -= halfT * vzErr * u2;
    }

    position.x -= halfT * vxErr;
    position.y -= halfT * vyErr;
    position.z -= halfT * vzErr;
    lastHistPos = position;
    recomputeBounds();
}

void Tracker::appendHistory(float x, float y, float z, float t) {
    if (histCount >= MAX_HISTORY) {
        // 2:1 decimation preserves the entire trajectory from start to present
        int dst = 0;
        for (int src = 0; src < histCount; src += 2) {
            histX[dst] = histX[src];
            histY[dst] = histY[src];
            histZ[dst] = histZ[src];
            histT[dst] = histT[src];
            dst++;
        }
        histCount = dst;
        segStartHistIdx /= 2;
    }

    histX[histCount] = x;
    histY[histCount] = y;
    histZ[histCount] = z;
    histT[histCount] = t;
    histCount++;

    lastHistTime = t;
    lastHistPos = {x, y, z};

    if (histCount == 1) {
        bounds[0] = bounds[1] = x;
        bounds[2] = bounds[3] = y;
        bounds[4] = bounds[5] = z;
    } else {
        if (x < bounds[0]) bounds[0] = x;
        if (x > bounds[1]) bounds[1] = x;
        if (y < bounds[2]) bounds[2] = y;
        if (y > bounds[3]) bounds[3] = y;
        if (z < bounds[4]) bounds[4] = z;
        if (z > bounds[5]) bounds[5] = z;
    }
}

void Tracker::recomputeBounds() {
    if (histCount <= 0) {
        for (int i = 0; i < 6; i++) bounds[i] = 0.0f;
        return;
    }
    bounds[0] = bounds[1] = histX[0];
    bounds[2] = bounds[3] = histY[0];
    bounds[4] = bounds[5] = histZ[0];
    for (int i = 1; i < histCount; i++) {
        if (histX[i] < bounds[0]) bounds[0] = histX[i];
        if (histX[i] > bounds[1]) bounds[1] = histX[i];
        if (histY[i] < bounds[2]) bounds[2] = histY[i];
        if (histY[i] > bounds[3]) bounds[3] = histY[i];
        if (histZ[i] < bounds[4]) bounds[4] = histZ[i];
        if (histZ[i] > bounds[5]) bounds[5] = histZ[i];
    }
}

bool Tracker::isStationary() const { return stationary; }
Tracker::Point3D Tracker::getPosition() const { return position; }
Tracker::Quaternion Tracker::getQuaternion() const { return {ahrs.q0, ahrs.q1, ahrs.q2, ahrs.q3}; }
float Tracker::getHeadingRad() const { return headingRad; }
int Tracker::getStepCount() const { return stepCount; }
float Tracker::getTotalDistance() const { return totalDistance; }
const float* Tracker::getHistoryX() const { return histX; }
const float* Tracker::getHistoryY() const { return histY; }
const float* Tracker::getHistoryZ() const { return histZ; }
int Tracker::getHistoryCount() const { return histCount; }

void Tracker::getBounds(float range[6]) const {
    for (int i = 0; i < 6; i++) range[i] = bounds[i];
}
