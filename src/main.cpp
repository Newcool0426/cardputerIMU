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
constexpr int MAX_PLAYBACK_POINTS = 1500;
constexpr int RAM_FALLBACK_MAX_SAMPLES = 1500; // ~30s @ 50Hz in RAM when no SD card

constexpr float DEFAULT_YAW = 0.785f;    // 45 deg
constexpr float DEFAULT_PITCH = 0.55f;   // ~31 deg elevation (3D iso)
constexpr float TOPDOWN_PITCH = 1.56f;   // ~89 deg (2D bird's-eye view)

Tracker tracker;
Recorder recorder;
AppState appState = AppState::IDLE;

bool imuReady = false;
bool sdReady = false;
bool gRecToSD = false;
int gFileCount = 0;
char gFileList[Recorder::MAX_FILES][64];
int gPlayFileIndex = 0;
char gStatusNote[64] = {};

// 3D camera angles (Z-up)
float gYaw = DEFAULT_YAW;
float gPitch = DEFAULT_PITCH;
bool gTopDown = false;

// Recording timing
uint32_t gRecStartMs = 0;
uint32_t gLastSampleUs = 0;
uint32_t gLastRecDrawMs = 0;
uint32_t gRecSampleIdx = 0;
bool gRecForceDraw = false;

// Playback data (allocated cleanly within available heap)
PostProcessor::RawSample* gPbRawSamples = nullptr;
int gPbRawCount = 0;
Recorder::HeaderV2 gPbHeader{};

PostProcessor::Result gPbOptResult;
PostProcessor::Result gPbRtResult; // Real-time recorded trajectory for OPT vs RAW comparison

// RAM-only fallback cache when recording without an SD card
PostProcessor::RawSample* gRamRecSamples = nullptr;
float* gRamRecPx = nullptr;
float* gRamRecPy = nullptr;
float* gRamRecPz = nullptr;
int gRamRecCount = 0;
Recorder::HeaderV2 gRamRecHeader{};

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

void setStatusNote(const char* msg) {
    if (!msg) {
        gStatusNote[0] = '\0';
        return;
    }
    strncpy(gStatusNote, msg, sizeof(gStatusNote) - 1);
    gStatusNote[sizeof(gStatusNote) - 1] = '\0';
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

void freeRamRecBuffers() {
    PostProcessor::freeMem(gRamRecSamples); gRamRecSamples = nullptr;
    PostProcessor::freeMem(gRamRecPx);      gRamRecPx = nullptr;
    PostProcessor::freeMem(gRamRecPy);      gRamRecPy = nullptr;
    PostProcessor::freeMem(gRamRecPz);      gRamRecPz = nullptr;
    gRamRecCount = 0;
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
    if (!imuReady) {
        setStatusNote("IMU N/A");
        return;
    }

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
        Serial.printf("[CAL] gRef=%.4f gyroBias=(%.3f, %.3f, %.3f)\n", gRef, bx, by, bz);
        if (showDone) {
            Display::drawCalibrating(100, "Calibration OK!");
            delay(350);
        }
        setStatusNote("Calibrated OK");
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

    if (!PostProcessor::process(gPbRawSamples, gPbRawCount, opts, gPbOptResult, MAX_PLAYBACK_POINTS)) {
        Serial.println("[OPT] PostProcessor failed (low heap), falling back to RAW");
        gPbUseOpt = false;
    }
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
    if (!imuReady) {
        setStatusNote("Err: IMU not found");
        gIdleNeedsRedraw = true;
        return;
    }

    freePlaybackBuffers();
    freeRamRecBuffers();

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

    gRecToSD = false;
    if (sdReady) {
        if (recorder.startRecording((uint8_t)tracker.getMode(), NOMINAL_SAMPLE_HZ,
                                    gRef, bx, by, bz)) {
            gRecToSD = true;
        }
    }

    if (!gRecToSD) {
        // RAM-only capture fallback (works even without an SD card!)
        gRamRecSamples = (PostProcessor::RawSample*)PostProcessor::allocMem(
            (size_t)RAM_FALLBACK_MAX_SAMPLES * sizeof(PostProcessor::RawSample));
        gRamRecPx = (float*)PostProcessor::allocMem((size_t)RAM_FALLBACK_MAX_SAMPLES * sizeof(float));
        gRamRecPy = (float*)PostProcessor::allocMem((size_t)RAM_FALLBACK_MAX_SAMPLES * sizeof(float));
        gRamRecPz = (float*)PostProcessor::allocMem((size_t)RAM_FALLBACK_MAX_SAMPLES * sizeof(float));
        gRamRecCount = 0;
        gRamRecHeader.mode = (uint8_t)tracker.getMode();
        gRamRecHeader.sampleRate = 50;
        gRamRecHeader.gRef = gRef;
        gRamRecHeader.gyroBiasX = bx;
        gRamRecHeader.gyroBiasY = by;
        gRamRecHeader.gyroBiasZ = bz;
    }

    tracker.reset();
    if (cnt > 0) {
        tracker.alignOrientation(sax / cnt, say / cnt, saz / cnt);
    }

    gRecStartMs = millis();
    gLastSampleUs = micros();
    gLastRecDrawMs = 0;
    gRecSampleIdx = 0;
    gRecForceDraw = true;
    appState = AppState::RECORDING;
    Serial.printf("[REC] Started (%s, mode=%s)\n",
                  gRecToSD ? "SD" : "RAM", modeShortName(tracker.getMode()));
}

void stopRecording() {
    if (gRecToSD && recorder.isRecording()) {
        const char* fn = recorder.getCurrentFilename();
        if (fn && fn[0] != '\0') {
            setStatusNote((fn[0] == '/') ? (fn + 1) : fn);
        }
        recorder.stopRecording();
    } else if (gRamRecCount > 0) {
        char buf[40];
        snprintf(buf, sizeof(buf), "RAM: %d pts (Press P)", gRamRecCount);
        setStatusNote(buf);
    }
    gRecToSD = false;
    enterIdle();
}

void finalizeRtResultBounds(int rtIdx, float rtDist, float tAcc) {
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
}

bool openRamPlayback() {
    if (!gRamRecSamples || gRamRecCount < 2) return false;
    freePlaybackBuffers();

    int n = gRamRecCount;
    gPbRawSamples = (PostProcessor::RawSample*)PostProcessor::allocMem(
        (size_t)n * sizeof(PostProcessor::RawSample));
    gPbRtResult.x = (float*)PostProcessor::allocMem((size_t)n * sizeof(float));
    gPbRtResult.y = (float*)PostProcessor::allocMem((size_t)n * sizeof(float));
    gPbRtResult.z = (float*)PostProcessor::allocMem((size_t)n * sizeof(float));
    gPbRtResult.t = (float*)PostProcessor::allocMem((size_t)n * sizeof(float));
    if (!gPbRawSamples || !gPbRtResult.x || !gPbRtResult.y || !gPbRtResult.z || !gPbRtResult.t) {
        freePlaybackBuffers();
        Display::drawError("Out of Memory");
        delay(1200);
        return false;
    }

    memcpy(gPbRawSamples, gRamRecSamples, (size_t)n * sizeof(PostProcessor::RawSample));
    float tAcc = 0.0f, rtDist = 0.0f;
    for (int i = 0; i < n; i++) {
        if (i > 0) {
            tAcc += gPbRawSamples[i].dt;
            float dx = gRamRecPx[i] - gRamRecPx[i - 1];
            float dy = gRamRecPy[i] - gRamRecPy[i - 1];
            float dz = gRamRecPz[i] - gRamRecPz[i - 1];
            rtDist += sqrtf(dx * dx + dy * dy + dz * dz);
        }
        gPbRtResult.x[i] = gRamRecPx[i];
        gPbRtResult.y[i] = gRamRecPy[i];
        gPbRtResult.z[i] = gRamRecPz[i];
        gPbRtResult.t[i] = tAcc;
    }
    finalizeRtResultBounds(n, rtDist, tAcc);

    gPbHeader = gRamRecHeader;
    gPbRawCount = n;
    gPbMode = (gPbHeader.mode == 0) ? Tracker::Mode::PDR : Tracker::Mode::INS;
    gPbUseOpt = true;
    gPbLoopClosure = false;
    gPbPaused = false;
    gPbSpeedMul = (tAcc > 40.0f) ? 2 : 1;

    // Free RAM cache temporarily while PostProcessor runs? Keep it safe by freeing before opt if tight
    recomputePlaybackOptimized();

    gPbCursor = 1;
    gPbSimSec = 0.0f;
    gPbLastTickMs = millis();
    gPbLastDrawMs = 0;
    gPbNeedsRedraw = true;
    appState = AppState::PLAYBACK;
    return true;
}

bool openAndOptimizePlayback(int fileIndex) {
    if (fileIndex < 0 || fileIndex >= gFileCount) return false;
    freePlaybackBuffers();
    freeRamRecBuffers();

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

    // Heap-aware sample budget so no-PSRAM ESP32-S3FN8 never hits OOM on long recordings!
    // Each sample uses ~28B (RawSample) + ~48B (PostProcessor temp) + ~16B (RT) ~= 92B.
    int maxSamples = 1800;
#ifdef ESP32
    uint32_t freeH = ESP.getFreeHeap();
    if (freeH > 60000) {
        int est = (int)((freeH - 45000) / 96);
        if (est < 400) est = 400;
        if (est > 12000) est = 12000;
        maxSamples = est;
    }
#endif

    int loadStride = (total > (uint32_t)maxSamples)
                         ? (int)((total + (uint32_t)maxSamples - 1) / (uint32_t)maxSamples)
                         : 1;
    int loadCap = (int)((total + (uint32_t)loadStride - 1) / (uint32_t)loadStride) + 1;

    gPbRawSamples = (PostProcessor::RawSample*)PostProcessor::allocMem(
        (size_t)loadCap * sizeof(PostProcessor::RawSample));
    gPbRtResult.x = (float*)PostProcessor::allocMem((size_t)loadCap * sizeof(float));
    gPbRtResult.y = (float*)PostProcessor::allocMem((size_t)loadCap * sizeof(float));
    gPbRtResult.z = (float*)PostProcessor::allocMem((size_t)loadCap * sizeof(float));
    gPbRtResult.t = (float*)PostProcessor::allocMem((size_t)loadCap * sizeof(float));

    if (!gPbRawSamples || !gPbRtResult.x || !gPbRtResult.y || !gPbRtResult.z || !gPbRtResult.t) {
        freePlaybackBuffers();
        Display::drawError("Out of Memory");
        delay(1200);
        return false;
    }

    recorder.seekPlaybackToStart();
    Recorder::Sample s;
    float tAcc = 0.0f;
    float dtBucket = 0.0f;
    float rtDist = 0.0f;
    float prevPx = 0.0f, prevPy = 0.0f, prevPz = 0.0f;
    int loaded = 0;

    for (uint32_t i = 0; i < total; i++) {
        if (!recorder.readNextSample(s)) break;
        float dt = (s.dt > 0.0005f && s.dt < 0.25f) ? s.dt : (1.0f / (float)gPbHeader.sampleRate);
        if (i > 0) {
            tAcc += dt;
            dtBucket += dt;
            float dx = s.px - prevPx, dy = s.py - prevPy, dz = s.pz - prevPz;
            rtDist += sqrtf(dx * dx + dy * dy + dz * dz);
        }
        prevPx = s.px; prevPy = s.py; prevPz = s.pz;

        if (((i % (uint32_t)loadStride) == 0 || i == total - 1) && loaded < loadCap) {
            gPbRawSamples[loaded].dt = (loaded == 0) ? dt : dtBucket;
            gPbRawSamples[loaded].ax = s.ax;
            gPbRawSamples[loaded].ay = s.ay;
            gPbRawSamples[loaded].az = s.az;
            gPbRawSamples[loaded].gx = s.gx;
            gPbRawSamples[loaded].gy = s.gy;
            gPbRawSamples[loaded].gz = s.gz;

            gPbRtResult.x[loaded] = s.px;
            gPbRtResult.y[loaded] = s.py;
            gPbRtResult.z[loaded] = s.pz;
            gPbRtResult.t[loaded] = tAcc;
            dtBucket = 0.0f;
            loaded++;
        }
    }
    recorder.closePlayback();

    if (loaded < 2) {
        freePlaybackBuffers();
        return false;
    }

    finalizeRtResultBounds(loaded, rtDist, tAcc);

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
    if (ks.left)  { gYaw -= 0.18f; changed = true; }
    if (ks.right) { gYaw += 0.18f; changed = true; }
    if (ks.up)    { gPitch += 0.15f; gTopDown = false; changed = true; }
    if (ks.down)  { gPitch -= 0.15f; gTopDown = false; changed = true; }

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
    Serial.begin(115200);
    delay(100);

    auto cfg = M5.config();
    cfg.internal_imu = true;
    M5Cardputer.begin(cfg, true);

    Display::begin();

    int csPin = M5.getPin(m5::sd_spi_cs);
    sdReady = recorder.begin(csPin);
    imuReady = M5.Imu.isEnabled();

    Serial.printf("[BOOT] board=%d disp=%dx%d rot=%d imu=%d sd=%d heap=%u\n",
                  (int)M5.getBoard(),
                  M5Cardputer.Display.width(),
                  M5Cardputer.Display.height(),
                  M5Cardputer.Display.getRotation(),
                  imuReady ? 1 : 0,
                  sdReady ? 1 : 0,
                  (unsigned)ESP.getFreeHeap());

    tracker.begin();
    tracker.setMode(Tracker::Mode::PDR);

    if (imuReady) {
        runCalibration(true);
    } else {
        setStatusNote("IMU not found!");
    }

    if (!sdReady) {
        setStatusNote("No SD (RAM live mode)");
    }

    refreshFileList();
    M5Cardputer.update();
    gIdleNeedsRedraw = true;
}

void loop() {
    uint32_t nowMs = millis();

    // Poll keyboard continuously (every loop in menus, 100Hz in recording)
    static uint32_t lastKeyPollMs = 0;
    bool keyChange = false;
    bool keyPressed = false;

    if (appState != AppState::RECORDING || (nowMs - lastKeyPollMs) >= 10) {
        lastKeyPollMs = nowMs;
        M5Cardputer.update();
        keyChange = M5Cardputer.Keyboard.isChange();
        keyPressed = M5Cardputer.Keyboard.isPressed();
    }

    switch (appState) {

    case AppState::IDLE: {
        if (keyChange && keyPressed) {
            auto ks = M5Cardputer.Keyboard.keysState();
            Serial.printf("[KEY] word=%u enter=%d del=%d bs=%d\n",
                          (unsigned)ks.word.size(), ks.enter, ks.del, ks.backspace);
            for (auto c : ks.word) {
                Serial.printf("[KEY] char='%c' (0x%02x)\n", c, (uint8_t)c);
                if (c == 'r' || c == 'R') {
                    startRecording();
                    break;
                } else if (c == 'p' || c == 'P') {
                    refreshFileList();
                    if (sdReady && gFileCount > 0) {
                        appState = AppState::PLAYBACK_SELECT;
                        gListNeedsRedraw = true;
                    } else if (gRamRecCount >= 2) {
                        openRamPlayback();
                    } else {
                        setStatusNote("No recordings yet");
                        gIdleNeedsRedraw = true;
                    }
                    break;
                } else if (c == 'm' || c == 'M') {
                    tracker.setMode(tracker.getMode() == Tracker::Mode::PDR
                                        ? Tracker::Mode::INS
                                        : Tracker::Mode::PDR);
                    gIdleNeedsRedraw = true;
                    break;
                } else if (c == 'c' || c == 'C') {
                    runCalibration(true);
                    gIdleNeedsRedraw = true;
                    break;
                } else if (c == 's' || c == 'S') {
                    sdReady = recorder.begin(M5.getPin(m5::sd_spi_cs));
                    refreshFileList();
                    setStatusNote(sdReady ? "SD Mounted OK" : "SD Failed (FAT32?)");
                    gIdleNeedsRedraw = true;
                    break;
                }
            }
        }

        static uint32_t lastIdleRefreshMs = 0;
        if (gIdleNeedsRedraw || (nowMs - lastIdleRefreshMs) >= 1500) {
            lastIdleRefreshMs = nowMs;
            gIdleNeedsRedraw = false;
            float bat = M5.Power.getBatteryVoltage();
            if (bat > 100.0f) bat *= 0.001f;
            if (!M5.Power.isCharging() && bat > 4.25f) bat = 4.25f;
            Display::drawIdle(imuReady, sdReady, gFileCount, bat,
                              modeLongName(tracker.getMode()), gStatusNote);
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
                gRecSampleIdx++;

                if (gRecToSD) {
                    Recorder::Sample s;
                    s.dt = dt;
                    s.ax = ax; s.ay = ay; s.az = az;
                    s.gx = gx; s.gy = gy; s.gz = gz;
                    s.q0 = q.q0; s.q1 = q.q1; s.q2 = q.q2; s.q3 = q.q3;
                    s.px = pos.x; s.py = pos.y; s.pz = pos.z;

                    if (!recorder.writeSample(s)) {
                        stopRecording();
                        Display::drawError("SD Write Fail");
                        delay(1200);
                        gIdleNeedsRedraw = true;
                        break;
                    }
                } else if (gRamRecSamples && (gRecSampleIdx & 1) == 0 &&
                           gRamRecCount < RAM_FALLBACK_MAX_SAMPLES) {
                    // Store at ~50Hz into RAM cache when no SD card is present
                    gRamRecSamples[gRamRecCount] = {dt * 2.0f, ax, ay, az, gx, gy, gz};
                    gRamRecPx[gRamRecCount] = pos.x;
                    gRamRecPy[gRamRecCount] = pos.y;
                    gRamRecPz[gRamRecCount] = pos.z;
                    gRamRecCount++;
                }
            }
        }

        if (keyChange && keyPressed) {
            auto ks = M5Cardputer.Keyboard.keysState();
            if (handleViewRotationKeys(ks)) {
                gRecForceDraw = true;
            }
            if (ks.esc || ks.del || ks.backspace) {
                stopRecording();
                break;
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
            const char* statStr = tracker.isStationary()
                                      ? (gRecToSD ? "STAT" : "RAM STAT")
                                      : (gRecToSD ? "" : "RAM");
            Display::drawRecording(tracker.getHistoryX(),
                                   tracker.getHistoryY(),
                                   tracker.getHistoryZ(),
                                   tracker.getHistoryCount(),
                                   gYaw, gPitch, bounds, recSec,
                                   modeShortName(tracker.getMode()),
                                   statStr,
                                   tracker.getStepCount(),
                                   tracker.getTotalDistance());
        }
        break;
    }

    case AppState::PLAYBACK_SELECT: {
        if (keyChange && keyPressed) {
            auto ks = M5Cardputer.Keyboard.keysState();
            if (ks.up) {
                if (gPlayFileIndex > 0) { gPlayFileIndex--; gListNeedsRedraw = true; }
            }
            if (ks.down) {
                if (gPlayFileIndex + 1 < gFileCount) { gPlayFileIndex++; gListNeedsRedraw = true; }
            }
            if (ks.enter) {
                if (!openAndOptimizePlayback(gPlayFileIndex)) {
                    gListNeedsRedraw = true;
                }
                break;
            }
            if (ks.del || ks.backspace || ks.esc) {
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
            if (ks.del || ks.backspace || ks.esc) {
                enterIdle();
                break;
            }
            if (ks.space) {
                gPbPaused = !gPbPaused;
                gPbLastTickMs = nowMs;
                gPbNeedsRedraw = true;
            }
            for (auto c : ks.word) {
                if (c == 'p' || c == 'P') {
                    enterIdle();
                    break;
                } else if (c == ' ' && !ks.space) {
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
                    if (gPbOptResult.count >= 2) {
                        gPbUseOpt = !gPbUseOpt;
                        gPbNeedsRedraw = true;
                    }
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
                snprintf(tag, sizeof(tag), "OPT:%s%s%s",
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
