#include <M5Cardputer.h>
#include <cmath>
#include <cstring>
#include "Tracker.h"
#include "Recorder.h"
#include "PostProcessor.h"
#include "Display.h"

enum class AppState : uint8_t {
    IDLE,
    RECORDING,
    PLAYBACK_SELECT,
    PLAYBACK
};

namespace {
constexpr uint32_t SAMPLE_INTERVAL_US = 10000; // 100 Hz IMU capture
constexpr uint16_t NOMINAL_SAMPLE_HZ = 100;
constexpr uint32_t REC_DRAW_INTERVAL_MS = 85;  // ~12 Hz display refresh during recording
constexpr uint32_t PB_DRAW_INTERVAL_MS = 50;   // 20 Hz playback refresh
constexpr int MAX_OFFLINE_SAMPLES = 60000;     // up to 10 min @ 100 Hz (~1.68 MB PSRAM)
constexpr int MAX_PLAYBACK_POINTS = 3000;

constexpr float DEFAULT_YAW = 0.785f;    // 45 deg
constexpr float DEFAULT_PITCH = 0.55f;   // ~31 deg elevation (3D iso)
constexpr float TOPDOWN_PITCH = 1.56f;   // ~89 deg (2D bird's-eye view)

Tracker tracker;
Recorder recorder;
AppState appState = AppState::IDLE;

bool imuReady = false;
bool sdReady = false;
int gFileCount = 0;
char gFileList[Recorder::MAX_FILES][64];
int gPlayFileIndex = 0;
char gLastSaved[64] = {};

// 3D camera angles (Z-up)
float gYaw = DEFAULT_YAW;
float gPitch = DEFAULT_PITCH;
bool gTopDown = false;

// Recording timing
uint32_t gRecStartMs = 0;
uint32_t gLastSampleUs = 0;
uint32_t gLastRecDrawMs = 0;
bool gRecForceDraw = false;

// Playback data (allocated in PSRAM / heap while in PLAYBACK)
PostProcessor::RawSample* gPbRawSamples = nullptr;
int gPbRawCount = 0;
Recorder::HeaderV2 gPbHeader{};

PostProcessor::Result gPbOptResult;
PostProcessor::Result gPbRtResult; // Real-time recorded trajectory for OPT vs RAW comparison

bool gPbUseOpt = true;
bool gPbLoopClosure = false;
Tracker::Mode gPbMode = Tracker::Mode::PDR;
bool gPbPaused = false;
int gPbSpeedMul = 1; // 1x, 2x, 4x
int gPbCursor = 0;
float gPbSimSec = 0.0f;
uint32_t gPbLastTickMs = 0;
uint32_t gPbLastDrawMs = 0;
bool gPbNeedsRedraw = true;

bool gIdleNeedsRedraw = true;
bool gListNeedsRedraw = true;

const char* modeShortName(Tracker::Mode m) {
    return (m == Tracker::Mode::PDR) ? "PDR" : "INS";
}

const char* modeLongName(Tracker::Mode m) {
    return (m == Tracker::Mode::PDR) ? "PDR(Walk)" : "INS(3D)";
}

void refreshFileList() {
    if (!sdReady) {
        gFileCount = 0;
        return;
    }
    gFileCount = recorder.getFileList(".bin", gFileList);
    if (gFileCount > 0 && gPlayFileIndex >= gFileCount) {
        gPlayFileIndex = gFileCount - 1;
    } else if (gFileCount == 0) {
        gPlayFileIndex = 0;
    }
}

void freePlaybackBuffers() {
    PostProcessor::freeMem(gPbRawSamples);
    gPbRawSamples = nullptr;
    gPbRawCount = 0;
    gPbOptResult.release();
    gPbRtResult.release();
    recorder.closePlayback();
}

void runCalibration(bool showDone) {
    if (!imuReady) return;

    constexpr int N = 150; // ~1.5s at 100Hz
    double sumGx = 0, sumGy = 0, sumGz = 0;
    double sumG = 0;
    int valid = 0;

    Display::drawCalibrating(0, "Keep Cardputer STILL!");
    delay(250);

    for (int i = 0; i < N; i++) {
        M5.Imu.update();
        float ax = 0, ay = 0, az = 1, gx = 0, gy = 0, gz = 0;
        if (M5.Imu.getAccel(&ax, &ay, &az) && M5.Imu.getGyro(&gx, &gy, &gz)) {
            sumGx += gx;
            sumGy += gy;
            sumGz += gz;
            sumG += sqrtf(ax * ax + ay * ay + az * az);
            valid++;
        }
        if ((i % 10) == 0 || i == N - 1) {
            int pct = ((i + 1) * 100) / N;
            Display::drawCalibrating(pct, "Keep Cardputer STILL!");
        }
        delay(10);
    }

    if (valid > 10) {
        float bx = (float)(sumGx / valid);
        float by = (float)(sumGy / valid);
        float bz = (float)(sumGz / valid);
        float gRef = (float)(sumG / valid);
        tracker.setCalibration(bx, by, bz, gRef);
        if (showDone) {
            Display::drawCalibrating(100, "Calibration OK!");
            delay(350);
        }
    }
}

void recomputePlaybackOptimized() {
    if (!gPbRawSamples || gPbRawCount < 2) return;

    char msg[48];
    snprintf(msg, sizeof(msg), "Recomputing [%s%s]...",
             modeShortName(gPbMode), gPbLoopClosure ? "+LOOP" : "");
    Display::drawProcessing(msg);

    PostProcessor::Options opts;
    opts.mode = gPbMode;
    opts.loopClosure = gPbLoopClosure;
    opts.initGRef = gPbHeader.gRef;
    opts.initGyroBias[0] = gPbHeader.gyroBiasX;
    opts.initGyroBias[1] = gPbHeader.gyroBiasY;
    opts.initGyroBias[2] = gPbHeader.gyroBiasZ;

    PostProcessor::process(gPbRawSamples, gPbRawCount, opts, gPbOptResult, MAX_PLAYBACK_POINTS);
    gPbNeedsRedraw = true;
}

void enterIdle() {
    appState = AppState::IDLE;
    freePlaybackBuffers();
    tracker.reset();
    refreshFileList();
    gIdleNeedsRedraw = true;
}

void startRecording() {
    if (!imuReady || !sdReady) return;

    float bx, by, bz;
    tracker.getGyroBias(bx, by, bz);
    float gRef = tracker.getGravityRef();

    // Brief 200ms orientation alignment to current holding posture
    Display::drawProcessing("Aligning gravity...");
    float sax = 0, say = 0, saz = 0;
    int cnt = 0;
    for (int i = 0; i < 20; i++) {
        M5.Imu.update();
        float ax = 0, ay = 0, az = 1;
        if (M5.Imu.getAccel(&ax, &ay, &az)) {
            sax += ax; say += ay; saz += az;
            cnt++;
        }
        delay(10);
    }

    if (!recorder.startRecording((uint8_t)tracker.getMode(), NOMINAL_SAMPLE_HZ,
                                 gRef, bx, by, bz)) {
        Display::drawError("SD Open Fail");
        delay(1500);
        enterIdle();
        return;
    }

    tracker.reset();
    if (cnt > 0) {
        tracker.alignOrientation(sax / cnt, say / cnt, saz / cnt);
    }

    gRecStartMs = millis();
    gLastSampleUs = micros();
    gLastRecDrawMs = 0;
    gRecForceDraw = true;
    appState = AppState::RECORDING;
}

void stopRecording() {
    if (recorder.isRecording()) {
        const char* fn = recorder.getCurrentFilename();
        if (fn && fn[0] != '\0') {
            strncpy(gLastSaved, (fn[0] == '/') ? (fn + 1) : fn, sizeof(gLastSaved) - 1);
            gLastSaved[sizeof(gLastSaved) - 1] = '\0';
        }
        recorder.stopRecording();
    }
    enterIdle();
}

bool openAndOptimizePlayback(int fileIndex) {
    if (fileIndex < 0 || fileIndex >= gFileCount) return false;
    freePlaybackBuffers();

    Display::drawProcessing("Loading recording...");
    if (!recorder.openPlayback(gFileList[fileIndex])) {
        Display::drawError("File Open Fail");
        delay(1200);
        return false;
    }

    gPbHeader = recorder.getPlaybackHeader();
    uint32_t total = recorder.getPlaybackTotal();
    if (total < 2) {
        recorder.closePlayback();
        Display::drawError("Too Few Samples");
        delay(1200);
        return false;
    }

    int loadCount = (total > (uint32_t)MAX_OFFLINE_SAMPLES) ? MAX_OFFLINE_SAMPLES : (int)total;
    gPbRawSamples = (PostProcessor::RawSample*)PostProcessor::allocMem(
        (size_t)loadCount * sizeof(PostProcessor::RawSample));

    // Also downsample real-time recorded positions for OPT vs RAW comparison
    int rtStride = (loadCount > MAX_PLAYBACK_POINTS)
                       ? ((loadCount + MAX_PLAYBACK_POINTS - 1) / MAX_PLAYBACK_POINTS)
                       : 1;
    int rtCap = (loadCount + rtStride - 1) / rtStride + 1;
    gPbRtResult.x = (float*)PostProcessor::allocMem((size_t)rtCap * sizeof(float));
    gPbRtResult.y = (float*)PostProcessor::allocMem((size_t)rtCap * sizeof(float));
    gPbRtResult.z = (float*)PostProcessor::allocMem((size_t)rtCap * sizeof(float));
    gPbRtResult.t = (float*)PostProcessor::allocMem((size_t)rtCap * sizeof(float));

    if (!gPbRawSamples || !gPbRtResult.x || !gPbRtResult.y || !gPbRtResult.z || !gPbRtResult.t) {
        freePlaybackBuffers();
        Display::drawError("Out of Memory");
        delay(1200);
        return false;
    }

    recorder.seekPlaybackToStart();
    Recorder::Sample s;
    float tAcc = 0.0f;
    float rtDist = 0.0f;
    float prevPx = 0.0f, prevPy = 0.0f, prevPz = 0.0f;
    int rtIdx = 0;
    int loaded = 0;

    for (int i = 0; i < loadCount; i++) {
        if (!recorder.readNextSample(s)) break;
        float dt = (s.dt > 0.0005f && s.dt < 0.25f) ? s.dt : (1.0f / (float)gPbHeader.sampleRate);
        if (loaded > 0) {
            tAcc += dt;
            float dx = s.px - prevPx, dy = s.py - prevPy, dz = s.pz - prevPz;
            rtDist += sqrtf(dx * dx + dy * dy + dz * dz);
        }
        prevPx = s.px; prevPy = s.py; prevPz = s.pz;

        gPbRawSamples[loaded].dt = dt;
        gPbRawSamples[loaded].ax = s.ax;
        gPbRawSamples[loaded].ay = s.ay;
        gPbRawSamples[loaded].az = s.az;
        gPbRawSamples[loaded].gx = s.gx;
        gPbRawSamples[loaded].gy = s.gy;
        gPbRawSamples[loaded].gz = s.gz;

        if ((loaded % rtStride) == 0 && rtIdx < rtCap) {
            gPbRtResult.x[rtIdx] = s.px;
            gPbRtResult.y[rtIdx] = s.py;
            gPbRtResult.z[rtIdx] = s.pz;
            gPbRtResult.t[rtIdx] = tAcc;
            rtIdx++;
        }
        loaded++;
    }
    recorder.closePlayback();

    if (loaded < 2) {
        freePlaybackBuffers();
        return false;
    }

    // Ensure final RT point is included
    if (rtIdx < rtCap && (loaded - 1) % rtStride != 0) {
        gPbRtResult.x[rtIdx] = prevPx;
        gPbRtResult.y[rtIdx] = prevPy;
        gPbRtResult.z[rtIdx] = prevPz;
        gPbRtResult.t[rtIdx] = tAcc;
        rtIdx++;
    }

    gPbRtResult.count = rtIdx;
    gPbRtResult.totalDistance = rtDist;
    gPbRtResult.totalDuration = tAcc;
    gPbRtResult.stepCount = 0;
    if (rtIdx > 0) {
        gPbRtResult.bounds[0] = gPbRtResult.bounds[1] = gPbRtResult.x[0];
        gPbRtResult.bounds[2] = gPbRtResult.bounds[3] = gPbRtResult.y[0];
        gPbRtResult.bounds[4] = gPbRtResult.bounds[5] = gPbRtResult.z[0];
        for (int i = 1; i < rtIdx; i++) {
            if (gPbRtResult.x[i] < gPbRtResult.bounds[0]) gPbRtResult.bounds[0] = gPbRtResult.x[i];
            if (gPbRtResult.x[i] > gPbRtResult.bounds[1]) gPbRtResult.bounds[1] = gPbRtResult.x[i];
            if (gPbRtResult.y[i] < gPbRtResult.bounds[2]) gPbRtResult.bounds[2] = gPbRtResult.y[i];
            if (gPbRtResult.y[i] > gPbRtResult.bounds[3]) gPbRtResult.bounds[3] = gPbRtResult.y[i];
            if (gPbRtResult.z[i] < gPbRtResult.bounds[4]) gPbRtResult.bounds[4] = gPbRtResult.z[i];
            if (gPbRtResult.z[i] > gPbRtResult.bounds[5]) gPbRtResult.bounds[5] = gPbRtResult.z[i];
        }
    }

    gPbRawCount = loaded;
    gPbMode = (gPbHeader.mode == 0) ? Tracker::Mode::PDR : Tracker::Mode::INS;
    gPbUseOpt = true;
    gPbLoopClosure = false;
    gPbPaused = false;
    gPbSpeedMul = (tAcc > 40.0f) ? 2 : 1;

    recomputePlaybackOptimized();

    gPbCursor = 1;
    gPbSimSec = 0.0f;
    gPbLastTickMs = millis();
    gPbLastDrawMs = 0;
    gPbNeedsRedraw = true;
    appState = AppState::PLAYBACK;
    return true;
}

bool handleViewRotationKeys(const Keyboard_Class::KeysState& ks) {
    bool changed = false;
    for (auto c : ks.word) {
        if (c == '4' || c == ',') { gYaw -= 0.18f; changed = true; }
        else if (c == '6' || c == '/') { gYaw += 0.18f; changed = true; }
        else if (c == '8' || c == ';') { gPitch += 0.15f; gTopDown = false; changed = true; }
        else if (c == '2' || c == '.') { gPitch -= 0.15f; gTopDown = false; changed = true; }
        else if (c == 't' || c == 'T') {
            gTopDown = !gTopDown;
            gPitch = gTopDown ? TOPDOWN_PITCH : DEFAULT_PITCH;
            changed = true;
        }
    }

    if (gPitch < 0.0f) gPitch = 0.0f;
    if (gPitch > TOPDOWN_PITCH) gPitch = TOPDOWN_PITCH;
    return changed;
}
} // namespace

void setup() {
    auto cfg = M5.config();
    cfg.internal_imu = true;
    M5Cardputer.begin(cfg, true);
    M5Cardputer.Display.setRotation(1);
    M5Cardputer.Display.setTextSize(1);

    Display::begin();
    delay(200);

    int csPin = M5.getPin(m5::sd_spi_cs);
    sdReady = recorder.begin(csPin);
    imuReady = M5.Imu.isEnabled();

    tracker.begin();
    tracker.setMode(Tracker::Mode::PDR);

    if (imuReady) {
        runCalibration(true);
    }

    refreshFileList();
    gIdleNeedsRedraw = true;
}

void loop() {
    // During RECORDING, keep keyboard polling decoupled (~50Hz) so IMU runs cleanly at 100Hz
    static uint32_t lastKeyPollMs = 0;
    uint32_t nowMs = millis();
    bool keyChange = false;
    bool keyPressed = false;

    if (appState != AppState::RECORDING || (nowMs - lastKeyPollMs) >= 20) {
        lastKeyPollMs = nowMs;
        M5Cardputer.update();
        keyChange = M5Cardputer.Keyboard.isChange();
        keyPressed = M5Cardputer.Keyboard.isPressed();
    }

    switch (appState) {

    case AppState::IDLE: {
        if (keyChange && keyPressed) {
            auto ks = M5Cardputer.Keyboard.keysState();
            for (auto c : ks.word) {
                if (c == 'r' || c == 'R') {
                    if (imuReady && sdReady) {
                        startRecording();
                    }
                    break;
                } else if (c == 'p' || c == 'P') {
                    refreshFileList();
                    if (sdReady && gFileCount > 0) {
                        appState = AppState::PLAYBACK_SELECT;
                        gListNeedsRedraw = true;
                    }
                    break;
                } else if (c == 'm' || c == 'M') {
                    tracker.setMode(tracker.getMode() == Tracker::Mode::PDR
                                        ? Tracker::Mode::INS
                                        : Tracker::Mode::PDR);
                    gIdleNeedsRedraw = true;
                    break;
                } else if (c == 'c' || c == 'C') {
                    if (imuReady) {
                        runCalibration(true);
                        gIdleNeedsRedraw = true;
                    }
                    break;
                }
            }
        }

        static uint32_t lastIdleRefreshMs = 0;
        if (gIdleNeedsRedraw || (nowMs - lastIdleRefreshMs) >= 1500) {
            lastIdleRefreshMs = nowMs;
            gIdleNeedsRedraw = false;
            float bat = M5.Power.getBatteryVoltage();
            // M5.Power.getBatteryVoltage() may return mV (>100) or V
            if (bat > 100.0f) bat *= 0.001f;
            if (!M5.Power.isCharging() && bat > 4.25f) bat = 4.25f;
            Display::drawIdle(imuReady, sdReady, gFileCount, bat,
                              modeLongName(tracker.getMode()), gLastSaved);
        }
        break;
    }

    case AppState::RECORDING: {
        uint32_t nowUs = micros();
        uint32_t elapsedUs = nowUs - gLastSampleUs;
        if (elapsedUs >= SAMPLE_INTERVAL_US) {
            float dt = (float)elapsedUs * 1e-6f;
            if (dt > 0.05f) dt = 0.05f;
            if (dt < 0.001f) dt = 0.001f;
            gLastSampleUs = nowUs;

            M5.Imu.update();
            float ax = 0, ay = 0, az = 1, gx = 0, gy = 0, gz = 0;
            if (M5.Imu.getAccel(&ax, &ay, &az) && M5.Imu.getGyro(&gx, &gy, &gz)) {
                tracker.update(ax, ay, az, gx, gy, gz, dt);
                auto pos = tracker.getPosition();
                auto q = tracker.getQuaternion();

                Recorder::Sample s;
                s.dt = dt;
                s.ax = ax; s.ay = ay; s.az = az;
                s.gx = gx; s.gy = gy; s.gz = gz;
                s.q0 = q.q0; s.q1 = q.q1; s.q2 = q.q2; s.q3 = q.q3;
                s.px = pos.x; s.py = pos.y; s.pz = pos.z;

                if (!recorder.writeSample(s)) {
                    stopRecording();
                    Display::drawError("SD Write Fail");
                    delay(1500);
                    gIdleNeedsRedraw = true;
                    break;
                }
            }
        }

        if (keyChange && keyPressed) {
            auto ks = M5Cardputer.Keyboard.keysState();
            if (handleViewRotationKeys(ks)) {
                gRecForceDraw = true;
            }
            for (auto c : ks.word) {
                if (c == 'r' || c == 'R') {
                    stopRecording();
                    break;
                }
            }
            if (appState != AppState::RECORDING) break;
        }

        // Decoupled display redraw (~12 Hz)
        if (gRecForceDraw || (nowMs - gLastRecDrawMs) >= REC_DRAW_INTERVAL_MS) {
            gLastRecDrawMs = nowMs;
            gRecForceDraw = false;
            float bounds[6];
            tracker.getBounds(bounds);
            int recSec = (int)((nowMs - gRecStartMs) / 1000);
            Display::drawRecording(tracker.getHistoryX(),
                                   tracker.getHistoryY(),
                                   tracker.getHistoryZ(),
                                   tracker.getHistoryCount(),
                                   gYaw, gPitch, bounds, recSec,
                                   modeShortName(tracker.getMode()),
                                   tracker.isStationary() ? "STAT" : "",
                                   tracker.getStepCount(),
                                   tracker.getTotalDistance());
        }
        break;
    }

    case AppState::PLAYBACK_SELECT: {
        if (keyChange && keyPressed) {
            auto ks = M5Cardputer.Keyboard.keysState();
            if (ks.enter) {
                if (!openAndOptimizePlayback(gPlayFileIndex)) {
                    gListNeedsRedraw = true;
                }
                break;
            }
            if (ks.del) {
                enterIdle();
                break;
            }

            for (auto c : ks.word) {
                if (c == 'p' || c == 'P') {
                    enterIdle();
                    break;
                } else if (c == '8' || c == ';') {
                    if (gPlayFileIndex > 0) { gPlayFileIndex--; gListNeedsRedraw = true; }
                } else if (c == '2' || c == '.') {
                    if (gPlayFileIndex + 1 < gFileCount) { gPlayFileIndex++; gListNeedsRedraw = true; }
                } else if (c >= '1' && c <= '9') {
                    int idx = c - '1';
                    if (idx < gFileCount) { gPlayFileIndex = idx; gListNeedsRedraw = true; }
                } else if (c == '\r' || c == '\n') {
                    if (!openAndOptimizePlayback(gPlayFileIndex)) {
                        gListNeedsRedraw = true;
                    }
                    break;
                }
            }
            if (appState != AppState::PLAYBACK_SELECT) break;
        }

        if (gListNeedsRedraw) {
            gListNeedsRedraw = false;
            const char* names[Recorder::MAX_FILES];
            for (int i = 0; i < gFileCount; i++) names[i] = gFileList[i];
            Display::drawFileList(names, gFileCount, gPlayFileIndex);
        }
        break;
    }

    case AppState::PLAYBACK: {
        const PostProcessor::Result& active = gPbUseOpt ? gPbOptResult : gPbRtResult;
        if (active.count < 2) {
            enterIdle();
            break;
        }

        if (keyChange && keyPressed) {
            auto ks = M5Cardputer.Keyboard.keysState();
            if (handleViewRotationKeys(ks)) {
                gPbNeedsRedraw = true;
            }
            if (ks.del) {
                enterIdle();
                break;
            }
            for (auto c : ks.word) {
                if (c == 'p' || c == 'P') {
                    enterIdle();
                    break;
                } else if (c == ' ') {
                    gPbPaused = !gPbPaused;
                    gPbLastTickMs = nowMs;
                    gPbNeedsRedraw = true;
                } else if (c == 'r' || c == 'R') {
                    gPbCursor = 1;
                    gPbSimSec = 0.0f;
                    gPbPaused = false;
                    gPbLastTickMs = nowMs;
                    gPbNeedsRedraw = true;
                } else if (c == 'o' || c == 'O') {
                    gPbUseOpt = !gPbUseOpt;
                    gPbNeedsRedraw = true;
                } else if (c == 'l' || c == 'L') {
                    gPbLoopClosure = !gPbLoopClosure;
                    gPbUseOpt = true;
                    recomputePlaybackOptimized();
                    gPbLastTickMs = nowMs;
                } else if (c == 'm' || c == 'M') {
                    gPbMode = (gPbMode == Tracker::Mode::PDR)
                                  ? Tracker::Mode::INS
                                  : Tracker::Mode::PDR;
                    gPbUseOpt = true;
                    recomputePlaybackOptimized();
                    gPbLastTickMs = nowMs;
                } else if (c == 'f' || c == 'F') {
                    gPbSpeedMul = (gPbSpeedMul == 1) ? 2 : ((gPbSpeedMul == 2) ? 4 : 1);
                    gPbNeedsRedraw = true;
                }
            }
            if (appState != AppState::PLAYBACK) break;
        }

        // Advance playback cursor based on real recording timestamps
        if (!gPbPaused && gPbCursor < active.count) {
            float dtWall = (float)(nowMs - gPbLastTickMs) * 0.001f;
            if (dtWall > 0.25f) dtWall = 0.25f;
            gPbLastTickMs = nowMs;
            gPbSimSec += dtWall * (float)gPbSpeedMul;

            while (gPbCursor < active.count && active.t[gPbCursor] <= gPbSimSec) {
                gPbCursor++;
            }
            gPbNeedsRedraw = true;
        } else {
            gPbLastTickMs = nowMs;
        }

        if (gPbCursor > active.count) gPbCursor = active.count;
        if (gPbCursor < 1) gPbCursor = 1;

        if (gPbNeedsRedraw && (nowMs - gPbLastDrawMs >= PB_DRAW_INTERVAL_MS || gPbPaused || gPbCursor == active.count)) {
            gPbLastDrawMs = nowMs;
            gPbNeedsRedraw = false;

            char tag[32];
            if (gPbUseOpt) {
                snprintf(tag, sizeof(tag), "%s:%s%s%s",
                         "OPT",
                         modeShortName(gPbMode),
                         gPbLoopClosure ? "+L" : "",
                         (gPbCursor >= active.count) ? " END" : (gPbPaused ? " ||" : ""));
            } else {
                snprintf(tag, sizeof(tag), "RAW%s",
                         (gPbCursor >= active.count) ? " END" : (gPbPaused ? " ||" : ""));
            }

            float curSec = active.t[gPbCursor - 1];
            Display::drawPlayback(active.x, active.y, active.z, active.count,
                                  gPbCursor, gYaw, gPitch, active.bounds,
                                  curSec, active.totalDuration, tag,
                                  active.totalDistance, active.stepCount);
        }
        break;
    }

    }
}
