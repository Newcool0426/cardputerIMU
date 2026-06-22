#include <M5Cardputer.h>
#include "Tracker.h"
#include "Recorder.h"
#include "Display.h"

enum State { IDLE, RECORDING, PLAYBACK_SELECT, PLAYBACK };
static Tracker tracker;
static Recorder recorder;
static State state = IDLE;
static bool imuReady = false;
static bool sdReady = false;
static int gFileCount = 0;
static int gPlayFileIndex = 0;
static constexpr int SAMPLE_INTERVAL_US = 20000;

static float gDispX[Tracker::MAX_HISTORY];
static float gDispY[Tracker::MAX_HISTORY];
static float gDispZ[Tracker::MAX_HISTORY];
static int gDispCount = 0;
static float gRange[6];

static int gRecSampleCount = 0;
static int gPbTotal = 0;
static int gPbPlayed = 0;

static float gYaw = 0.785f;
static float gPitch = -0.524f;

static void addToDisplay(float x, float y, float z) {
    if (gDispCount < Tracker::MAX_HISTORY) {
        gDispX[gDispCount] = x;
        gDispY[gDispCount] = y;
        gDispZ[gDispCount] = z;
        gDispCount++;
    } else {
        memmove(gDispX, gDispX + 1, (Tracker::MAX_HISTORY - 1) * sizeof(float));
        memmove(gDispY, gDispY + 1, (Tracker::MAX_HISTORY - 1) * sizeof(float));
        memmove(gDispZ, gDispZ + 1, (Tracker::MAX_HISTORY - 1) * sizeof(float));
        gDispX[Tracker::MAX_HISTORY - 1] = x;
        gDispY[Tracker::MAX_HISTORY - 1] = y;
        gDispZ[Tracker::MAX_HISTORY - 1] = z;
    }
}

static void computeRange() {
    if (gDispCount == 0) return;
    float mnX = gDispX[0], mxX = gDispX[0];
    float mnY = gDispY[0], mxY = gDispY[0];
    float mnZ = gDispZ[0], mxZ = gDispZ[0];
    for (int i = 1; i < gDispCount; i++) {
        if (gDispX[i] < mnX) mnX = gDispX[i];
        if (gDispX[i] > mxX) mxX = gDispX[i];
        if (gDispY[i] < mnY) mnY = gDispY[i];
        if (gDispY[i] > mxY) mxY = gDispY[i];
        if (gDispZ[i] < mnZ) mnZ = gDispZ[i];
        if (gDispZ[i] > mxZ) mxZ = gDispZ[i];
    }
    gRange[0] = mnX; gRange[1] = mxX;
    gRange[2] = mnY; gRange[3] = mxY;
    gRange[4] = mnZ; gRange[5] = mxZ;
}

static void enterIdle() {
    state = IDLE;
    tracker.reset();
    recorder.closePlayback();
    gDispCount = 0;
    gRecSampleCount = 0;
    gPlayFileIndex = 0;
    gPbTotal = 0;
    gPbPlayed = 0;
}

static void startRecording() {
    if (!recorder.startRecording()) return;
    tracker.reset();
    gDispCount = 0;
    gRecSampleCount = 0;
    state = RECORDING;
}

static void stopRecording() {
    recorder.stopRecording();
    enterIdle();
}

static void selectAndPlay(int fileIndex) {
    char list[Recorder::MAX_FILES][64];
    int n = recorder.getFileList(".bin", list);
    if (fileIndex >= 0 && fileIndex < n) {
        Display::clear();
        if (recorder.openPlayback(list[fileIndex])) {
            recorder.seekPlaybackToStart();
            float mnX=1e10f, mxX=-1e10f;
            float mnY=1e10f, mxY=-1e10f;
            float mnZ=1e10f, mxZ=-1e10f;
            uint32_t readCount = 0;
            Recorder::Sample ps;
            while (recorder.readNextSample(ps)) {
                if (ps.px < mnX) mnX = ps.px;
                if (ps.px > mxX) mxX = ps.px;
                if (ps.py < mnY) mnY = ps.py;
                if (ps.py > mxY) mxY = ps.py;
                if (ps.pz < mnZ) mnZ = ps.pz;
                if (ps.pz > mxZ) mxZ = ps.pz;
                readCount++;
            }
            gPbTotal = (int)readCount;
            gRange[0] = mnX; gRange[1] = mxX;
            gRange[2] = mnY; gRange[3] = mxY;
            gRange[4] = mnZ; gRange[5] = mxZ;
            recorder.seekPlaybackToStart();
            gPbPlayed = 0;
            gDispCount = 0;
            state = PLAYBACK;
        }
    }
}

void setup() {
    auto cfg = M5.config();
    cfg.internal_imu = true;
    M5Cardputer.begin(cfg, true);
    M5Cardputer.Display.setRotation(1);
    M5Cardputer.Display.setTextSize(1);

    Display::begin();
    delay(500);

    int csPin = M5.getPin(m5::sd_spi_cs);
    sdReady = recorder.begin(csPin);

    imuReady = M5.Imu.isEnabled();
    if (imuReady) {
        float gx = 0, gy = 0, gz = 0;
        for (int i = 0; i < 100; i++) {
            M5.Imu.update();
            float ax, ay, az, tgx, tgy, tgz;
            M5.Imu.getAccel(&ax, &ay, &az);
            M5.Imu.getGyro(&tgx, &tgy, &tgz);
            gx += tgx; gy += tgy; gz += tgz;
            delay(20);
        }
        gx /= 100; gy /= 100; gz /= 100;
        tracker.setGyroBias(gx, gy, gz);
    }

    tracker.begin();
    gFileCount = 0;
}

void loop() {
    M5Cardputer.update();
    bool keyChange = M5Cardputer.Keyboard.isChange();
    bool keyPressed = M5Cardputer.Keyboard.isPressed();

    static unsigned long lastRefresh = 0;
    if (millis() - lastRefresh > 2000) {
        lastRefresh = millis();
        char list[Recorder::MAX_FILES][64];
        gFileCount = recorder.getFileList(".bin", list);
    }

    switch (state) {

    case IDLE: {
        if (keyChange && keyPressed) {
            auto ks = M5Cardputer.Keyboard.keysState();
            for (auto c : ks.word) {
                if (c == 'r' || c == 'R') {
                    if (imuReady && sdReady) {
                        startRecording();
                        Display::clear();
                    }
                    break;
                }
                if (c == 'p' || c == 'P') {
                    if (sdReady && gFileCount > 0) {
                        state = PLAYBACK_SELECT;
                        Display::clear();
                    }
                    break;
                }
            }
        }

        static unsigned long lastIdleRefresh = 0;
        if (millis() - lastIdleRefresh > 1000) {
            lastIdleRefresh = millis();
            float bat = M5.Power.getBatteryVoltage();
            if (!M5.Power.isCharging() && bat > 4.2f) bat = 4.2f;
            Display::drawIdle(imuReady, sdReady, gFileCount, bat);
        }
        break;
    }

    case RECORDING: {
        static unsigned long lastSampleUs = 0;
        unsigned long now = micros();

        if (now - lastSampleUs >= (unsigned long)SAMPLE_INTERVAL_US) {
            float dt = SAMPLE_INTERVAL_US * 1e-6f;
            lastSampleUs = now;

            M5.Imu.update();
            float ax, ay, az, gx, gy, gz;
            if (!M5.Imu.getAccel(&ax, &ay, &az)) break;
            if (!M5.Imu.getGyro(&gx, &gy, &gz)) break;

            tracker.update(ax, ay, az, gx, gy, gz, dt);
            auto pos = tracker.getPosition();

            Recorder::Sample s;
            s.ax = ax; s.ay = ay; s.az = az;
            s.gx = gx; s.gy = gy; s.gz = gz;
            s.q0 = 0; s.q1 = 0; s.q2 = 0; s.q3 = 0;
            s.px = pos.x; s.py = pos.y; s.pz = pos.z;

            if (!recorder.writeSample(s)) {
                stopRecording();
                Display::drawError("SD Write Fail");
                delay(2000);
                Display::clear();
                break;
            }
            gRecSampleCount++;

            addToDisplay(pos.x, pos.y, pos.z);
            computeRange();
            Display::drawRecording(gDispX, gDispY, gDispZ, gDispCount,
                                   gDispCount, gYaw, gPitch, gRange,
                                   gRecSampleCount,
                                   tracker.isStationary() ? "STAT" : "");
        }

        if (keyChange && keyPressed) {
            auto ks = M5Cardputer.Keyboard.keysState();
            if (ks.left)  { gYaw -= 0.15f; }
            if (ks.right) { gYaw += 0.15f; }
            if (ks.up)    { gPitch -= 0.15f; if (gPitch < -1.4f) gPitch = -1.4f; }
            if (ks.down)  { gPitch += 0.15f; if (gPitch >  1.4f) gPitch =  1.4f; }
            for (auto c : ks.word) {
                if (c == '4') { gYaw -= 0.15f; }
                if (c == '6') { gYaw += 0.15f; }
                if (c == '8') { gPitch -= 0.15f; if (gPitch < -1.4f) gPitch = -1.4f; }
                if (c == '2') { gPitch += 0.15f; if (gPitch >  1.4f) gPitch =  1.4f; }
                if (c == 'r' || c == 'R') {
                    stopRecording();
                    Display::clear();
                }
            }
        }
        break;
    }

    case PLAYBACK_SELECT: {
        if (keyChange && keyPressed) {
            auto ks = M5Cardputer.Keyboard.keysState();

            if (ks.del || ks.enter) {
                selectAndPlay(gPlayFileIndex);
                break;
            }

            if (ks.word.size() > 0) {
                char c = ks.word[0];
                if (c == 'p' || c == 'P') {
                    enterIdle();
                    Display::clear();
                } else if (c >= '1' && c <= '9') {
                    int idx = c - '1';
                    if (idx < gFileCount) gPlayFileIndex = idx;
                } else if (c == '\r' || c == '\n') {
                    selectAndPlay(gPlayFileIndex);
                }
            }
        }

        char list[Recorder::MAX_FILES][64];
        int n = recorder.getFileList(".bin", list);
        if (n > 0 && gPlayFileIndex >= n) gPlayFileIndex = n - 1;
        const char* names[Recorder::MAX_FILES];
        for (int i = 0; i < n; i++) names[i] = list[i];
        Display::drawFileList(names, n, gPlayFileIndex);
        break;
    }

    case PLAYBACK: {
        static unsigned long pbLastMs = 0;
        static bool pbEndDrawn = false;

        if (gPbPlayed == 0) {
            pbLastMs = 0;
            pbEndDrawn = false;
        }

        unsigned long now = millis();

        if (gPbPlayed < gPbTotal) {
            bool timeToDraw = (gPbPlayed == 0) || (now - pbLastMs >= 20);
            if (timeToDraw) {
                pbLastMs = now;
                Recorder::Sample s;
                if (recorder.readNextSample(s)) {
                    addToDisplay(s.px, s.py, s.pz);
                    Display::drawPlayback(gDispX, gDispY, gDispZ, gDispCount,
                                          gDispCount, gYaw, gPitch, gRange,
                                          gPbPlayed + 1, gPbTotal, "");
                    gPbPlayed++;
                }
            }
        } else {
            if (!pbEndDrawn) {
                Display::drawPlayback(gDispX, gDispY, gDispZ, gDispCount,
                                      gDispCount, gYaw, gPitch, gRange,
                                      gPbTotal, gPbTotal, "END");
                pbEndDrawn = true;
            }
        }

        if (keyChange && keyPressed) {
            auto ks = M5Cardputer.Keyboard.keysState();
            if (ks.left)  { gYaw -= 0.15f; }
            if (ks.right) { gYaw += 0.15f; }
            if (ks.up)    { gPitch -= 0.15f; if (gPitch < -1.4f) gPitch = -1.4f; }
            if (ks.down)  { gPitch += 0.15f; if (gPitch >  1.4f) gPitch =  1.4f; }
            for (auto c : ks.word) {
                if (c == '4') { gYaw -= 0.15f; }
                if (c == '6') { gYaw += 0.15f; }
                if (c == '8') { gPitch -= 0.15f; if (gPitch < -1.4f) gPitch = -1.4f; }
                if (c == '2') { gPitch += 0.15f; if (gPitch >  1.4f) gPitch =  1.4f; }
                if (c == 'p' || c == 'P') {
                    enterIdle();
                    Display::clear();
                }
            }
        }
        break;
    }

    }
}
