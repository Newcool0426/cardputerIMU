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
static int playFileIndex = 0;
static int fileCount = 0;
static const int SAMPLE_INTERVAL_US = 20000;

static float gPathX[Tracker::MAX_HISTORY];
static float gPathY[Tracker::MAX_HISTORY];
static float gPathZ[Tracker::MAX_HISTORY];

static float gPbX[Tracker::MAX_HISTORY];
static float gPbY[Tracker::MAX_HISTORY];
static float gPbZ[Tracker::MAX_HISTORY];
static int gPbTotal = 0;
static int gPbPlayed = 0;
static Tracker::Point3D gPbMin, gPbMax;

static void enterIdle() {
    state = IDLE;
    tracker.reset();
    recorder.closePlayback();
    playFileIndex = 0;
    gPbTotal = 0;
    gPbPlayed = 0;
}

static void startRecording() {
    if (!recorder.startRecording()) return;
    tracker.reset();
    state = RECORDING;
}

static void stopRecording() {
    recorder.stopRecording();
    enterIdle();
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
        const int calSamples = 100;
        for (int i = 0; i < calSamples; i++) {
            M5.Imu.update();
            float ax, ay, az, tgx, tgy, tgz;
            M5.Imu.getAccel(&ax, &ay, &az);
            M5.Imu.getGyro(&tgx, &tgy, &tgz);
            gx += tgx; gy += tgy; gz += tgz;
            delay(20);
        }
        gx /= calSamples; gy /= calSamples; gz /= calSamples;
        tracker.setGyroBias(gx, gy, gz);
    }

    tracker.begin();

    Recorder::FileEntry entries[32];
    fileCount = recorder.listFiles(entries, 32);
}

void loop() {
    M5Cardputer.update();
    bool keyChange = M5Cardputer.Keyboard.isChange();
    bool keyPressed = M5Cardputer.Keyboard.isPressed();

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
                    if (sdReady && fileCount > 0) {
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
            Recorder::FileEntry entries[32];
            fileCount = recorder.listFiles(entries, 32);
            float bat = M5.Power.getBatteryVoltage();
            if (!M5.Power.isCharging() && bat > 4.2f) bat = 4.2f;
            Display::drawIdle(imuReady, sdReady, fileCount, bat);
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

            bool ok = recorder.addSample(millis(), ax, ay, az, gx, gy, gz,
                                          pos.x, pos.y, pos.z);
            if (!ok) {
                stopRecording();
                Display::drawError("SD Write Fail");
                delay(2000);
                Display::clear();
                break;
            }

            int count = tracker.getHistoryCount();
            int elapsed = (recorder.getRecordedCount() * 20) / 1000;
            auto minB = tracker.getMinBounds();
            auto maxB = tracker.getMaxBounds();

            const auto* hist = tracker.getHistory();
            for (int i = 0; i < count; i++) {
                gPathX[i] = hist[i].x;
                gPathY[i] = hist[i].y;
                gPathZ[i] = hist[i].z;
            }
            Display::drawRecording(gPathX, gPathY, gPathZ, count, elapsed,
                                   minB.x, maxB.x, minB.y, maxB.y, minB.z, maxB.z);
        }

        if (keyChange && keyPressed) {
            auto ks = M5Cardputer.Keyboard.keysState();
            for (auto c : ks.word) {
                if (c == 'r' || c == 'R') {
                    stopRecording();
                    Display::clear();
                    break;
                }
            }
        }
        break;
    }

    case PLAYBACK_SELECT: {
        if (keyChange && keyPressed) {
            auto ks = M5Cardputer.Keyboard.keysState();

            if (ks.del || ks.enter) {
                Recorder::FileEntry entries[32];
                int n = recorder.listFiles(entries, 32);
                if (playFileIndex >= 0 && playFileIndex < n) {
                    Display::clear();
                    if (recorder.openPlayback(entries[playFileIndex].name)) {
                        uint32_t total = recorder.getPlaybackTotal();
                        int cap = total < Tracker::MAX_HISTORY ? total : Tracker::MAX_HISTORY;
                        gPbMin = {1e10f, 1e10f, 1e10f};
                        gPbMax = {-1e10f, -1e10f, -1e10f};
                        gPbTotal = 0;
                        for (int i = 0; i < cap; i++) {
                            Recorder::Sample s;
                            if (!recorder.readNextSample(s)) break;
                            gPbX[i] = s.px; gPbY[i] = s.py; gPbZ[i] = s.pz;
                            if (s.px < gPbMin.x) gPbMin.x = s.px;
                            if (s.py < gPbMin.y) gPbMin.y = s.py;
                            if (s.pz < gPbMin.z) gPbMin.z = s.pz;
                            if (s.px > gPbMax.x) gPbMax.x = s.px;
                            if (s.py > gPbMax.y) gPbMax.y = s.py;
                            if (s.pz > gPbMax.z) gPbMax.z = s.pz;
                            gPbTotal++;
                        }
                        recorder.closePlayback();
                        gPbPlayed = 1;
                        state = PLAYBACK;
                    }
                }
                break;
            }

            if (ks.word.size() > 0) {
                char c = ks.word[0];
                if (c == 'p' || c == 'P') {
                    enterIdle();
                    Display::clear();
                } else if (c >= '1' && c <= '9') {
                    int idx = c - '1';
                    if (idx < fileCount) {
                        playFileIndex = idx;
                    }
                }
            }
        }

        Recorder::FileEntry entries[32];
        fileCount = recorder.listFiles(entries, 32);
        const char* names[32];
        for (int i = 0; i < fileCount; i++) names[i] = entries[i].name;
        Display::drawFileList(names, fileCount, playFileIndex);
        break;
    }

    case PLAYBACK: {
        static unsigned long lastSampleMs = 0;

        if (gPbPlayed == 1) {
            lastSampleMs = millis();
        }

        unsigned long now = millis();
        if (now - lastSampleMs >= 20 && gPbPlayed <= gPbTotal) {
            lastSampleMs = now;
            int elapsed = (gPbPlayed * 20) / 1000;
            Display::drawPlayback(gPbX, gPbY, gPbZ, gPbTotal, gPbPlayed, elapsed,
                                  gPbMin.x, gPbMax.x, gPbMin.y, gPbMax.y,
                                  gPbMin.z, gPbMax.z);
            gPbPlayed++;

            if (gPbPlayed > gPbTotal) {
                delay(2000);
                enterIdle();
                Display::clear();
                break;
            }
        }

        if (keyChange && keyPressed) {
            auto ks = M5Cardputer.Keyboard.keysState();
            for (auto c : ks.word) {
                if (c == 'p' || c == 'P') {
                    enterIdle();
                    Display::clear();
                    break;
                }
            }
        }
        break;
    }

    }
}
