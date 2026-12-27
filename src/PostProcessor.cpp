#include "PostProcessor.h"
#include <cmath>
#include <cstdlib>
#include <cstring>

#if defined(ESP32) && defined(BOARD_HAS_PSRAM)
#include <esp32-hal-psram.h>
#endif

namespace {
constexpr float G_STD = 9.80665f;
constexpr float DEG2RAD = 0.017453292519943295f;
constexpr float PI_F = 3.14159265358979323846f;

inline float clampf(float v, float lo, float hi) {
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

// Zero-phase forward-backward 1st-order low-pass filter
void zeroPhaseLPF(float* data, int n, const float* dtArr, float tau) {
    if (n < 2 || tau <= 0.0f) return;
    // Forward pass
    float y = data[0];
    for (int i = 1; i < n; i++) {
        float a = dtArr[i] / (tau + dtArr[i]);
        y += a * (data[i] - y);
        data[i] = y;
    }
    // Backward pass
    y = data[n - 1];
    for (int i = n - 2; i >= 0; i--) {
        float a = dtArr[i + 1] / (tau + dtArr[i + 1]);
        y += a * (data[i] - y);
        data[i] = y;
    }
}

struct StatSeg {
    int start;
    int end;
    float midIdx;
    float bgx, bgy, bgz;
    float meanAcc;
};

struct OfflineMahony {
    float q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f;
    float intEx = 0.0f, intEy = 0.0f, intEz = 0.0f;

    void alignToAccel(float ax, float ay, float az) {
        float norm = sqrtf(ax * ax + ay * ay + az * az);
        if (norm < 1e-4f) {
            q0 = 1.0f; q1 = q2 = q3 = 0.0f;
            return;
        }
        ax /= norm; ay /= norm; az /= norm;
        float yz = sqrtf(ay * ay + az * az);
        float phi = (yz > 1e-5f) ? atan2f(ay, az) : 0.0f;
        float theta = atan2f(-ax, yz);
        float cp = cosf(phi * 0.5f), sp = sinf(phi * 0.5f);
        float ct = cosf(theta * 0.5f), st = sinf(theta * 0.5f);
        q0 = ct * cp;
        q1 = ct * sp;
        q2 = st * cp;
        q3 = -st * sp;
        float qn = sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
        if (qn > 1e-6f) {
            float inv = 1.0f / qn;
            q0 *= inv; q1 *= inv; q2 *= inv; q3 *= inv;
        }
        intEx = intEy = intEz = 0.0f;
    }

    void update(float gxRad, float gyRad, float gzRad,
                float ax, float ay, float az,
                float gRef, bool isStill, float dt) {
        float aNorm = sqrtf(ax * ax + ay * ay + az * az);
        if (aNorm > 1e-4f && gRef > 0.5f) {
            float aDev = fabsf((aNorm / gRef) - 1.0f);
            float kp = 0.0f, ki = 0.0f;
            if (isStill) {
                kp = 1.5f; ki = 0.04f;
            } else if (aDev < 0.08f) {
                kp = 0.55f; ki = 0.015f;
            } else if (aDev < 0.35f) {
                float w = 1.0f - (aDev - 0.08f) / 0.27f;
                kp = 0.55f * w; ki = 0.015f * w;
            }
            if (kp > 0.0f) {
                float invA = 1.0f / aNorm;
                float anx = ax * invA, any = ay * invA, anz = az * invA;
                float vx = 2.0f * (q1 * q3 - q0 * q2);
                float vy = 2.0f * (q2 * q3 + q0 * q1);
                float vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;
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
            q0 = nq0 * invQ; q1 = nq1 * invQ; q2 = nq2 * invQ; q3 = nq3 * invQ;
        }
    }
};
} // namespace

void* PostProcessor::allocMem(size_t bytes) {
    if (bytes == 0) return nullptr;
#if defined(ESP32) && defined(BOARD_HAS_PSRAM)
    if (psramFound()) {
        void* p = ps_malloc(bytes);
        if (p) return p;
    }
#endif
    return std::malloc(bytes);
}

void PostProcessor::freeMem(void* ptr) {
    if (ptr) std::free(ptr);
}

void PostProcessor::Result::release() {
    PostProcessor::freeMem(x); x = nullptr;
    PostProcessor::freeMem(y); y = nullptr;
    PostProcessor::freeMem(z); z = nullptr;
    PostProcessor::freeMem(t); t = nullptr;
    count = 0;
    stepCount = 0;
    totalDistance = 0.0f;
    totalDuration = 0.0f;
    for (int i = 0; i < 6; i++) bounds[i] = 0.0f;
}

bool PostProcessor::process(const RawSample* samples, int n,
                            const Options& opts, Result& out,
                            int maxOutPoints) {
    out.release();
    if (!samples || n < 2 || maxOutPoints < 2) return false;

    // Allocate working arrays
    float* dtArr   = (float*)allocMem((size_t)n * sizeof(float));
    float* timeArr = (float*)allocMem((size_t)n * sizeof(float));
    float* aNorm   = (float*)allocMem((size_t)n * sizeof(float));
    float* gMag    = (float*)allocMem((size_t)n * sizeof(float));
    uint8_t* isStat = (uint8_t*)allocMem((size_t)n * sizeof(uint8_t));
    float* awX     = (float*)allocMem((size_t)n * sizeof(float));
    float* awY     = (float*)allocMem((size_t)n * sizeof(float));
    float* awZ     = (float*)allocMem((size_t)n * sizeof(float));
    float* heading = (float*)allocMem((size_t)n * sizeof(float));
    float* px      = (float*)allocMem((size_t)n * sizeof(float));
    float* py      = (float*)allocMem((size_t)n * sizeof(float));
    float* pz      = (float*)allocMem((size_t)n * sizeof(float));

    auto cleanup = [&]() {
        freeMem(dtArr); freeMem(timeArr); freeMem(aNorm); freeMem(gMag);
        freeMem(isStat); freeMem(awX); freeMem(awY); freeMem(awZ);
        freeMem(heading); freeMem(px); freeMem(py); freeMem(pz);
    };

    if (!dtArr || !timeArr || !aNorm || !gMag || !isStat ||
        !awX || !awY || !awZ || !heading || !px || !py || !pz) {
        cleanup();
        return false;
    }

    // -----------------------------------------------------------------------
    // Pass 1: Sanitize dt, compute norms & non-causal stationary detection
    // -----------------------------------------------------------------------
    float initGRef = (opts.initGRef >= 0.85f && opts.initGRef <= 1.15f) ? opts.initGRef : 1.0f;
    float tCur = 0.0f;
    for (int i = 0; i < n; i++) {
        float dt = samples[i].dt;
        if (dt <= 0.0005f || dt > 0.25f) dt = 0.01f;
        dtArr[i] = dt;
        if (i > 0) tCur += dt;
        timeArr[i] = tCur;

        float ax = samples[i].ax, ay = samples[i].ay, az = samples[i].az;
        aNorm[i] = sqrtf(ax * ax + ay * ay + az * az);

        float gx = samples[i].gx - opts.initGyroBias[0];
        float gy = samples[i].gy - opts.initGyroBias[1];
        float gz = samples[i].gz - opts.initGyroBias[2];
        gMag[i] = sqrtf(gx * gx + gy * gy + gz * gz);
    }

    const int halfW = 10; // symmetric 21-sample (~0.21s) window
    for (int i = 0; i < n; i++) {
        int lo = (i - halfW > 0) ? (i - halfW) : 0;
        int hi = (i + halfW < n - 1) ? (i + halfW) : (n - 1);
        int cnt = hi - lo + 1;

        float sumA = 0.0f, sumG = 0.0f;
        for (int j = lo; j <= hi; j++) {
            sumA += aNorm[j] / initGRef;
            sumG += gMag[j];
        }
        float meanA = sumA / (float)cnt;
        float meanG = sumG / (float)cnt;

        float varA = 0.0f;
        for (int j = lo; j <= hi; j++) {
            float d = (aNorm[j] / initGRef) - meanA;
            varA += d * d;
        }
        float stdA = sqrtf(varA / (float)cnt);

        isStat[i] = (fabsf(meanA - 1.0f) < 0.055f && stdA < 0.022f && meanG < 2.6f) ? 1 : 0;
    }

    // Morphological cleanup: remove brief stationary blips (<12 samples)
    {
        int i = 0;
        while (i < n) {
            if (isStat[i]) {
                int j = i;
                while (j < n && isStat[j]) j++;
                if (j - i < 12) {
                    for (int k = i; k < j; k++) isStat[k] = 0;
                }
                i = j;
            } else {
                i++;
            }
        }
        // Bridge tiny non-stationary spikes (<8 samples)
        i = 0;
        while (i < n) {
            if (!isStat[i]) {
                int j = i;
                while (j < n && !isStat[j]) j++;
                if (i > 0 && j < n && (j - i) < 8) {
                    for (int k = i; k < j; k++) isStat[k] = 1;
                }
                i = j;
            } else {
                i++;
            }
        }
    }

    // -----------------------------------------------------------------------
    // Pass 2: Piecewise-linear gyro bias & refined global gravity norm
    // -----------------------------------------------------------------------
    static constexpr int MAX_STAT_SEGS = 64;
    StatSeg statSegs[MAX_STAT_SEGS];
    int numStatSegs = 0;

    float gRefSum = 0.0f;
    int gRefCount = 0;
    {
        int i = 0;
        while (i < n && numStatSegs < MAX_STAT_SEGS) {
            if (isStat[i]) {
                int j = i;
                double sgx = 0, sgy = 0, sgz = 0, sa = 0;
                while (j < n && isStat[j]) {
                    sgx += samples[j].gx;
                    sgy += samples[j].gy;
                    sgz += samples[j].gz;
                    sa += aNorm[j];
                    j++;
                }
                int len = j - i;
                if (len >= 15) {
                    StatSeg& seg = statSegs[numStatSegs++];
                    seg.start = i;
                    seg.end = j - 1;
                    seg.midIdx = 0.5f * (float)(i + j - 1);
                    seg.bgx = (float)(sgx / len);
                    seg.bgy = (float)(sgy / len);
                    seg.bgz = (float)(sgz / len);
                    seg.meanAcc = (float)(sa / len);
                    gRefSum += (float)sa;
                    gRefCount += len;
                }
                i = j;
            } else {
                i++;
            }
        }
    }

    float gRef = initGRef;
    if (gRefCount >= 20) {
        float estG = gRefSum / (float)gRefCount;
        if (estG >= 0.85f && estG <= 1.15f) gRef = estG;
    }

    auto getGyroBiasAt = [&](int idx, float& bx, float& by, float& bz) {
        if (numStatSegs == 0) {
            bx = opts.initGyroBias[0];
            by = opts.initGyroBias[1];
            bz = opts.initGyroBias[2];
            return;
        }
        if (numStatSegs == 1 || (float)idx <= statSegs[0].midIdx) {
            bx = statSegs[0].bgx; by = statSegs[0].bgy; bz = statSegs[0].bgz;
            return;
        }
        if ((float)idx >= statSegs[numStatSegs - 1].midIdx) {
            const auto& last = statSegs[numStatSegs - 1];
            bx = last.bgx; by = last.bgy; bz = last.bgz;
            return;
        }
        for (int k = 0; k < numStatSegs - 1; k++) {
            if ((float)idx >= statSegs[k].midIdx && (float)idx <= statSegs[k + 1].midIdx) {
                float span = statSegs[k + 1].midIdx - statSegs[k].midIdx;
                float u = (span > 1e-3f) ? (((float)idx - statSegs[k].midIdx) / span) : 0.0f;
                bx = statSegs[k].bgx + u * (statSegs[k + 1].bgx - statSegs[k].bgx);
                by = statSegs[k].bgy + u * (statSegs[k + 1].bgy - statSegs[k].bgy);
                bz = statSegs[k].bgz + u * (statSegs[k + 1].bgz - statSegs[k].bgz);
                return;
            }
        }
    };

    // -----------------------------------------------------------------------
    // Pass 3: Adaptive Mahony AHRS with exact initial gravity alignment
    // -----------------------------------------------------------------------
    OfflineMahony ahrs;
    {
        int initEnd = (numStatSegs > 0 && statSegs[0].start < 30)
                          ? ((statSegs[0].end - statSegs[0].start > 50)
                                 ? (statSegs[0].start + 50)
                                 : statSegs[0].end + 1)
                          : ((n < 20) ? n : 20);
        int initStart = (numStatSegs > 0 && statSegs[0].start < 30) ? statSegs[0].start : 0;
        float sax = 0, say = 0, saz = 0;
        int cnt = 0;
        for (int i = initStart; i < initEnd; i++) {
            sax += samples[i].ax;
            say += samples[i].ay;
            saz += samples[i].az;
            cnt++;
        }
        if (cnt > 0) ahrs.alignToAccel(sax / cnt, say / cnt, saz / cnt);
    }

    float curHeading = 0.0f;
    float prevWz = 0.0f;
    float invG = 1.0f / gRef;

    for (int i = 0; i < n; i++) {
        float bx, by, bz;
        getGyroBiasAt(i, bx, by, bz);

        float gxRad = (samples[i].gx - bx) * DEG2RAD;
        float gyRad = (samples[i].gy - by) * DEG2RAD;
        float gzRad = (samples[i].gz - bz) * DEG2RAD;

        bool still = (isStat[i] != 0);
        ahrs.update(gxRad, gyRad, gzRad,
                    samples[i].ax, samples[i].ay, samples[i].az,
                    gRef, still, dtArr[i]);

        float q0 = ahrs.q0, q1 = ahrs.q1, q2 = ahrs.q2, q3 = ahrs.q3;
        float r00 = q0 * q0 + q1 * q1 - q2 * q2 - q3 * q3;
        float r01 = 2.0f * (q1 * q2 - q0 * q3);
        float r02 = 2.0f * (q1 * q3 + q0 * q2);
        float r10 = 2.0f * (q1 * q2 + q0 * q3);
        float r11 = q0 * q0 - q1 * q1 + q2 * q2 - q3 * q3;
        float r12 = 2.0f * (q2 * q3 - q0 * q1);
        float r20 = 2.0f * (q1 * q3 - q0 * q2);
        float r21 = 2.0f * (q2 * q3 + q0 * q1);
        float r22 = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;

        float sax = samples[i].ax * invG;
        float say = samples[i].ay * invG;
        float saz = samples[i].az * invG;

        awX[i] = (r00 * sax + r01 * say + r02 * saz) * G_STD;
        awY[i] = (r10 * sax + r11 * say + r12 * saz) * G_STD;
        awZ[i] = (r20 * sax + r21 * say + r22 * saz - 1.0f) * G_STD;

        float wzW = r20 * gxRad + r21 * gyRad + r22 * gzRad;
        if (!still) {
            if (fabsf(wzW) > 0.004f) {
                curHeading += 0.5f * (prevWz + wzW) * dtArr[i];
            }
            prevWz = wzW;
        } else {
            prevWz = 0.0f;
        }
        heading[i] = curHeading;
    }

    // -----------------------------------------------------------------------
    // Pass 4: Mode-Specific Optimal Trajectory Reconstruction
    // -----------------------------------------------------------------------
    int stepCount = 0;

    if (opts.mode == Tracker::Mode::PDR) {
        // Build zero-phase bandpass gait waveform into awX (reusing buffer)
        // and DC baseline into awY
        memcpy(awX, awZ, (size_t)n * sizeof(float));
        zeroPhaseLPF(awX, n, dtArr, 0.048f); // ~3.3 Hz zero-phase LPF

        memcpy(awY, awX, (size_t)n * sizeof(float));
        zeroPhaseLPF(awY, n, dtArr, 0.55f);  // ~0.29 Hz zero-phase DC tracker

        for (int i = 0; i < n; i++) {
            awX[i] -= awY[i]; // zero-phase bandpass gait signal in awX
        }

        // Initialize position arrays to 0
        for (int i = 0; i < n; i++) {
            px[i] = 0.0f; py[i] = 0.0f; pz[i] = 0.0f;
        }

        // Detect all peak->valley steps globally and apply cosine-smoothed displacements
        float curX = 0.0f, curY = 0.0f;
        int prevStepEnd = 0;
        float lastStepTime = -10.0f;

        int i = 1;
        while (i < n - 1) {
            // Find local positive peak above threshold while non-stationary
            if (!isStat[i] && awX[i] > 0.75f && awX[i] >= awX[i - 1] && awX[i] >= awX[i + 1]) {
                int iPeak = i;
                float peakVal = awX[iPeak];

                // Search forward up to 0.65s for deepest valley
                int iValley = -1;
                float valleyVal = 0.0f;
                int j = iPeak + 1;
                while (j < n - 1 && (timeArr[j] - timeArr[iPeak]) <= 0.65f) {
                    if (isStat[j]) break;
                    if (awX[j] < valleyVal) {
                        valleyVal = awX[j];
                        iValley = j;
                    }
                    // If we already passed a deep valley and rose back near zero, stop searching
                    if (valleyVal < -0.45f && awX[j] > valleyVal + 0.35f) break;
                    j++;
                }

                if (iValley > iPeak && valleyVal < -0.45f) {
                    float amp = peakVal - valleyVal;
                    float stepTime = timeArr[iValley];
                    if (amp >= 1.45f && (stepCount == 0 || (stepTime - lastStepTime) >= 0.28f)) {
                        float L = clampf(0.48f * powf(amp, 0.25f), 0.35f, 1.15f);

                        // Circular mean heading across [iPeak .. iValley]
                        float sumCos = 0.0f, sumSin = 0.0f;
                        for (int k = iPeak; k <= iValley; k++) {
                            sumCos += cosf(heading[k]);
                            sumSin += sinf(heading[k]);
                        }
                        float stepH = atan2f(sumSin, sumCos);
                        float dx = L * cosf(stepH);
                        float dy = L * sinf(stepH);

                        // Fill flat from prevStepEnd to step start
                        int segStart = iPeak - 5;
                        if (segStart < prevStepEnd) segStart = prevStepEnd;
                        int segEnd = iValley + 5;
                        if (segEnd >= n) segEnd = n - 1;

                        for (int k = prevStepEnd; k < segStart; k++) {
                            px[k] = curX; py[k] = curY;
                        }
                        int span = segEnd - segStart;
                        if (span < 1) span = 1;
                        for (int k = segStart; k <= segEnd; k++) {
                            float u = (float)(k - segStart) / (float)span;
                            float ease = 0.5f * (1.0f - cosf(PI_F * u));
                            px[k] = curX + dx * ease;
                            py[k] = curY + dy * ease;
                        }
                        curX += dx;
                        curY += dy;
                        prevStepEnd = segEnd + 1;
                        stepCount++;
                        lastStepTime = stepTime;

                        i = iValley + 1;
                        continue;
                    }
                }
            }
            i++;
        }

        for (int k = prevStepEnd; k < n; k++) {
            px[k] = curX; py[k] = curY;
        }

        // Damped vertical Z trajectory from zero-phase smoothed awZ
        zeroPhaseLPF(awZ, n, dtArr, 0.03f);
        float vz = 0.0f, zPos = 0.0f;
        for (int k = 0; k < n; k++) {
            if (isStat[k]) {
                vz = 0.0f;
            } else {
                float az = awZ[k];
                if (fabsf(az) < 0.12f) az = 0.0f;
                vz = (vz + az * dtArr[k]) * expf(-dtArr[k] / 0.55f);
                zPos = (zPos + vz * dtArr[k]) * expf(-dtArr[k] / 6.0f);
            }
            pz[k] = zPos;
        }
    } else {
        // -------------------------------------------------------------------
        // INS Mode: Zero-phase LPF + Exact Segment-Wise ZUPT Linear Detrending
        // -------------------------------------------------------------------
        zeroPhaseLPF(awX, n, dtArr, 0.013f); // ~12 Hz zero-phase LPF
        zeroPhaseLPF(awY, n, dtArr, 0.013f);
        zeroPhaseLPF(awZ, n, dtArr, 0.013f);

        float curX = 0.0f, curY = 0.0f, curZ = 0.0f;
        int i = 0;
        while (i < n) {
            if (isStat[i]) {
                px[i] = curX; py[i] = curY; pz[i] = curZ;
                i++;
                continue;
            }

            // Found a non-stationary segment [segStart .. segEnd]
            int segStart = i;
            while (i < n && !isStat[i]) i++;
            int segEnd = i - 1;
            int segLen = segEnd - segStart + 1;
            float segDur = timeArr[segEnd] - timeArr[segStart];
            bool endsStationary = (i < n); // followed by a stationary anchor

            if (segLen < 2 || segDur < 1e-4f) {
                for (int k = segStart; k <= segEnd; k++) {
                    px[k] = curX; py[k] = curY; pz[k] = curZ;
                }
                continue;
            }

            // Integrate raw velocity inside segment using px/py/pz temporarily as vx/vy/vz
            float vx = 0.0f, vy = 0.0f, vz = 0.0f;
            px[segStart] = 0.0f; py[segStart] = 0.0f; pz[segStart] = 0.0f;

            if (endsStationary && segDur <= 25.0f) {
                for (int k = segStart + 1; k <= segEnd; k++) {
                    float dt = dtArr[k];
                    vx += 0.5f * (awX[k - 1] + awX[k]) * dt;
                    vy += 0.5f * (awY[k - 1] + awY[k]) * dt;
                    vz += 0.5f * (awZ[k - 1] + awZ[k]) * dt;
                    px[k] = vx; py[k] = vy; pz[k] = vz;
                }
                // Exact linear velocity detrending so v(segEnd) == 0
                float vxErr = px[segEnd], vyErr = py[segEnd], vzErr = pz[segEnd];
                for (int k = segStart; k <= segEnd; k++) {
                    float u = (timeArr[k] - timeArr[segStart]) / segDur;
                    px[k] -= vxErr * u;
                    py[k] -= vyErr * u;
                    pz[k] -= vzErr * u;
                }
            } else {
                // Very long uninterrupted segment: remove segment mean accel + gentle damping
                double mx = 0, my = 0, mz = 0;
                for (int k = segStart; k <= segEnd; k++) {
                    mx += awX[k]; my += awY[k]; mz += awZ[k];
                }
                float meanX = (float)(mx / segLen);
                float meanY = (float)(my / segLen);
                float meanZ = (float)(mz / segLen);

                for (int k = segStart + 1; k <= segEnd; k++) {
                    float dt = dtArr[k];
                    float damp = expf(-dt / 4.5f);
                    vx = (vx + 0.5f * ((awX[k - 1] - meanX) + (awX[k] - meanX)) * dt) * damp;
                    vy = (vy + 0.5f * ((awY[k - 1] - meanY) + (awY[k] - meanY)) * dt) * damp;
                    vz = (vz + 0.5f * ((awZ[k - 1] - meanZ) + (awZ[k] - meanZ)) * dt) * damp;
                    px[k] = vx; py[k] = vy; pz[k] = vz;
                }
            }

            // Trapezoidal integrate detrended velocity into position in-place
            float prevVx = px[segStart], prevVy = py[segStart], prevVz = pz[segStart];
            px[segStart] = curX; py[segStart] = curY; pz[segStart] = curZ;
            for (int k = segStart + 1; k <= segEnd; k++) {
                float curVx = px[k], curVy = py[k], curVz = pz[k];
                float dt = dtArr[k];
                curX += 0.5f * (prevVx + curVx) * dt;
                curY += 0.5f * (prevVy + curVy) * dt;
                curZ += 0.5f * (prevVz + curVz) * dt;
                px[k] = curX; py[k] = curY; pz[k] = curZ;
                prevVx = curVx; prevVy = curVy; prevVz = curVz;
            }
        }
    }

    // -----------------------------------------------------------------------
    // Pass 5: Compute cumulative arc length & optional Loop Closure
    // -----------------------------------------------------------------------
    float totalDist = 0.0f;
    // Reuse aNorm buffer to store cumulative arc length
    aNorm[0] = 0.0f;
    for (int i = 1; i < n; i++) {
        float dx = px[i] - px[i - 1];
        float dy = py[i] - py[i - 1];
        float dz = pz[i] - pz[i - 1];
        totalDist += sqrtf(dx * dx + dy * dy + dz * dz);
        aNorm[i] = totalDist;
    }

    if (opts.loopClosure && totalDist > 0.2f) {
        float errX = px[n - 1] - px[0];
        float errY = py[n - 1] - py[0];
        float errZ = pz[n - 1] - pz[0];
        for (int i = 0; i < n; i++) {
            float u = aNorm[i] / totalDist;
            px[i] -= errX * u;
            py[i] -= errY * u;
            pz[i] -= errZ * u;
        }
    }

    // -----------------------------------------------------------------------
    // Downsample cleanly to <= maxOutPoints for fast, smooth playback
    // -----------------------------------------------------------------------
    int stride = 1;
    if (n > maxOutPoints) {
        stride = (n + maxOutPoints - 1) / maxOutPoints;
    }
    int outCount = (n + stride - 1) / stride;
    bool needLast = (((outCount - 1) * stride) < (n - 1));
    if (needLast) outCount++;

    out.x = (float*)allocMem((size_t)outCount * sizeof(float));
    out.y = (float*)allocMem((size_t)outCount * sizeof(float));
    out.z = (float*)allocMem((size_t)outCount * sizeof(float));
    out.t = (float*)allocMem((size_t)outCount * sizeof(float));
    if (!out.x || !out.y || !out.z || !out.t) {
        out.release();
        cleanup();
        return false;
    }

    int oi = 0;
    for (int i = 0; i < n; i += stride) {
        out.x[oi] = px[i];
        out.y[oi] = py[i];
        out.z[oi] = pz[i];
        out.t[oi] = timeArr[i];
        oi++;
    }
    if (needLast) {
        out.x[oi] = px[n - 1];
        out.y[oi] = py[n - 1];
        out.z[oi] = pz[n - 1];
        out.t[oi] = timeArr[n - 1];
        oi++;
    }

    out.count = oi;
    out.stepCount = stepCount;
    out.totalDistance = totalDist;
    out.totalDuration = timeArr[n - 1];

    out.bounds[0] = out.bounds[1] = out.x[0];
    out.bounds[2] = out.bounds[3] = out.y[0];
    out.bounds[4] = out.bounds[5] = out.z[0];
    for (int i = 1; i < out.count; i++) {
        if (out.x[i] < out.bounds[0]) out.bounds[0] = out.x[i];
        if (out.x[i] > out.bounds[1]) out.bounds[1] = out.x[i];
        if (out.y[i] < out.bounds[2]) out.bounds[2] = out.y[i];
        if (out.y[i] > out.bounds[3]) out.bounds[3] = out.y[i];
        if (out.z[i] < out.bounds[4]) out.bounds[4] = out.z[i];
        if (out.z[i] > out.bounds[5]) out.bounds[5] = out.z[i];
    }

    cleanup();
    return true;
}
