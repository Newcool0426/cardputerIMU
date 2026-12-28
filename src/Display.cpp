#include "Display.h"
#include <M5Cardputer.h>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace {
constexpr int SCREEN_W = 240;
constexpr int SCREEN_H = 135;
constexpr int VIEW_TOP = 2;
constexpr int VIEW_BOT = 104;
constexpr int VIEW_CX = 120;
constexpr int VIEW_CY = (VIEW_TOP + VIEW_BOT) / 2;
constexpr int STATUS_Y = 105;
constexpr int MAX_DRAW_LINES = 450;

M5Canvas* gCanvas = nullptr;
bool gSpriteReady = false;

inline LovyanGFX* getTarget() {
    if (gSpriteReady && gCanvas) return gCanvas;
    return &M5Cardputer.Display;
}

inline void flushTarget() {
    if (gSpriteReady && gCanvas) {
        gCanvas->pushSprite(0, 0);
    }
}

uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b) {
    return ((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3);
}

uint16_t heatColor(float t) {
    if (t < 0.0f) t = 0.0f;
    if (t > 1.0f) t = 1.0f;
    if (t < 0.5f) {
        uint8_t g = 128 + (uint8_t)(t * 2.0f * 127.0f);
        return rgb565(0, g, 255 - (uint8_t)(t * 2.0f * 255.0f));
    } else {
        uint8_t r = (uint8_t)((t - 0.5f) * 2.0f * 255.0f);
        uint8_t g = 255 - (uint8_t)((t - 0.5f) * 2.0f * 127.0f);
        return rgb565(r, g, 0);
    }
}

// Precomputed Z-up 3D projection parameters
struct ProjParams {
    float cy, sy, cp, sp;
    ProjParams(float yaw, float pitch)
        : cy(cosf(yaw)), sy(sinf(yaw)), cp(cosf(pitch)), sp(sinf(pitch)) {}
};

// World Z = Up, XY = horizontal ground plane.
// yaw rotates around World Z; pitch is camera elevation above XY plane (0=side, pi/2=top-down).
inline void project(float wx, float wy, float wz, const ProjParams& p,
                    float& sx, float& sy) {
    float rx = wx * p.cy - wy * p.sy;
    float ry = wx * p.sy + wy * p.cy;
    sx = rx;
    sy = -(wz * p.cp + ry * p.sp);
}

void fitScale(const float* xs, const float* ys, const float* zs, int count,
              const ProjParams& p, float& scale, float& ox, float& oy) {
    if (count < 2) {
        scale = 20.0f;
        ox = (float)VIEW_CX;
        oy = (float)VIEW_CY;
        return;
    }

    // Subsample when count is large to keep fitScale fast
    int step = (count > 600) ? (count / 600) : 1;
    float mnX = 1e10f, mxX = -1e10f, mnY = 1e10f, mxY = -1e10f;
    for (int i = 0; i < count; i += step) {
        float sx, sy;
        project(xs[i], ys[i], zs[i], p, sx, sy);
        if (sx < mnX) mnX = sx;
        if (sx > mxX) mxX = sx;
        if (sy < mnY) mnY = sy;
        if (sy > mxY) mxY = sy;
    }
    // Always include last point
    {
        float sx, sy;
        project(xs[count - 1], ys[count - 1], zs[count - 1], p, sx, sy);
        if (sx < mnX) mnX = sx;
        if (sx > mxX) mxX = sx;
        if (sy < mnY) mnY = sy;
        if (sy > mxY) mxY = sy;
    }

    float rX = mxX - mnX;
    if (rX < 0.10f) rX = 0.10f;
    float rY = mxY - mnY;
    if (rY < 0.10f) rY = 0.10f;

    float avW = (float)(SCREEN_W - 28);
    float avH = (float)(VIEW_BOT - VIEW_TOP - 14);
    float sX = avW / rX;
    float sY = avH / rY;
    scale = (sX < sY) ? sX : sY;
    if (scale > 120.0f) scale = 120.0f;

    // Exact screen centering: ((mn+mx)/2)*scale + offset == VIEW_C
    ox = (float)VIEW_CX - (mnX + mxX) * 0.5f * scale;
    oy = (float)VIEW_CY - (mnY + mxY) * 0.5f * scale;
}

float niceStep(float range) {
    if (range < 0.05f) return 0.0f;
    float mag = powf(10.0f, floorf(log10f(range)));
    float res = range / mag;
    if (res < 1.5f) return 0.2f * mag;
    if (res < 3.5f) return 0.5f * mag;
    if (res < 7.5f) return 1.0f * mag;
    return 2.0f * mag;
}

void drawAxisFrame(LovyanGFX* d, const ProjParams& p, float scale, float ox, float oy,
                   const float range[6]) {
    float mnX = range[0], mxX = range[1];
    float mnY = range[2], mxY = range[3];
    float mnZ = range[4], mxZ = range[5];

    float rX = mxX - mnX;
    float rY = mxY - mnY;
    float rZ = mxZ - mnZ;
    if (rX < 0.05f) { mxX = mnX + 0.05f; rX = 0.05f; }
    if (rY < 0.05f) { mxY = mnY + 0.05f; rY = 0.05f; }
    if (rZ < 0.05f) { mxZ = mnZ + 0.05f; rZ = 0.05f; }
    if (scale < 0.1f) return;

    auto axProj = [&](float x, float y, float z, int& sx, int& sy) {
        float px, py;
        project(x, y, z, p, px, py);
        sx = (int)(px * scale + ox);
        sy = (int)(py * scale + oy);
    };

    int oX, oY, xX, xY, yX, yY, zX, zY;
    axProj(mnX, mnY, mnZ, oX, oY);
    axProj(mxX, mnY, mnZ, xX, xY);
    axProj(mnX, mxY, mnZ, yX, yY);
    axProj(mnX, mnY, mxZ, zX, zY);

    float sX = niceStep(rX);
    float sY = niceStep(rY);

    // Subtle horizontal XY floor grid at z = mnZ
    uint16_t gridCol = rgb565(42, 42, 48);
    if (sX > 0.0f && sY > 0.0f) {
        int g1x, g1y, g2x, g2y;
        int lines = 0;
        for (float v = sX; v < rX - sX * 0.35f && lines < 12; v += sX, lines++) {
            axProj(mnX + v, mnY, mnZ, g1x, g1y);
            axProj(mnX + v, mxY, mnZ, g2x, g2y);
            d->drawLine(g1x, g1y, g2x, g2y, gridCol);
        }
        lines = 0;
        for (float v = sY; v < rY - sY * 0.35f && lines < 12; v += sY, lines++) {
            axProj(mnX, mnY + v, mnZ, g1x, g1y);
            axProj(mxX, mnY + v, mnZ, g2x, g2y);
            d->drawLine(g1x, g1y, g2x, g2y, gridCol);
        }
        // Floor outer edges
        int cX, cY;
        axProj(mxX, mxY, mnZ, cX, cY);
        d->drawLine(xX, xY, cX, cY, gridCol);
        d->drawLine(yX, yY, cX, cY, gridCol);
    }

    // Main RGB axes
    d->drawLine(oX, oY, xX, xY, TFT_RED);
    d->drawLine(oX, oY, yX, yY, TFT_GREEN);
    d->drawLine(oX, oY, zX, zY, TFT_BLUE);

    // Axis labels + range span (meters)
    d->setTextSize(1);
    if (xX >= 0 && xX < SCREEN_W - 12 && xY >= VIEW_TOP && xY < VIEW_BOT - 8) {
        d->setTextColor(TFT_RED);
        d->setCursor(xX + 2, xY - 4);
        d->print("X");
    }
    if (yX >= 0 && yX < SCREEN_W - 12 && yY >= VIEW_TOP && yY < VIEW_BOT - 8) {
        d->setTextColor(TFT_GREEN);
        d->setCursor(yX + 2, yY - 4);
        d->print("Y");
    }
    if (zX >= 0 && zX < SCREEN_W - 12 && zY >= VIEW_TOP && zY < VIEW_BOT - 8) {
        d->setTextColor(TFT_BLUE);
        d->setCursor(zX + 2, zY - 4);
        d->print("Z");
    }

    // Show grid scale legend in top-right corner
    float gridRef = (sX >= sY) ? sX : sY;
    if (gridRef > 0.0f) {
        d->setTextColor(rgb565(130, 130, 140));
        d->setCursor(SCREEN_W - 58, VIEW_TOP + 1);
        d->printf("g:%.1fm", gridRef);
    }
}

void drawTrajectory3D(const float* xs, const float* ys, const float* zs, int count,
                      int currentIdx, float yaw, float pitch, const float range[6],
                      const char* line1Left, const char* line1Right, const char* line2) {
    LovyanGFX* d = getTarget();
    if (!gSpriteReady) d->startWrite();

    d->fillScreen(TFT_BLACK);
    d->setClipRect(0, VIEW_TOP, SCREEN_W, VIEW_BOT - VIEW_TOP);

    if (count >= 2 && currentIdx >= 2) {
        int endIdx = (currentIdx <= count) ? currentIdx : count;
        ProjParams proj(yaw, pitch);

        float scale, ox, oy;
        fitScale(xs, ys, zs, count, proj, scale, ox, oy);

        drawAxisFrame(d, proj, scale, ox, oy, range);

        // Color gradient along progress (cyan -> green -> yellow -> red) so patrol direction is clear
        int totalSegs = endIdx - 1;
        int step = (totalSegs > MAX_DRAW_LINES) ? (totalSegs / MAX_DRAW_LINES) : 1;

        float s1x, s1y, s2x, s2y;
        int prev = 0;
        project(xs[0], ys[0], zs[0], proj, s1x, s1y);
        int x1 = (int)(s1x * scale + ox);
        int y1 = (int)(s1y * scale + oy);

        // Start marker (green circle)
        d->fillCircle(x1, y1, 3, TFT_GREEN);

        for (int i = step; i < endIdx; i += step) {
            project(xs[i], ys[i], zs[i], proj, s2x, s2y);
            int x2 = (int)(s2x * scale + ox);
            int y2 = (int)(s2y * scale + oy);
            float t = (float)i / (float)(endIdx - 1);
            d->drawLine(x1, y1, x2, y2, heatColor(t));
            x1 = x2;
            y1 = y2;
            prev = i;
        }
        // Final segment to exact current point
        if (prev < endIdx - 1) {
            project(xs[endIdx - 1], ys[endIdx - 1], zs[endIdx - 1], proj, s2x, s2y);
            int x2 = (int)(s2x * scale + ox);
            int y2 = (int)(s2y * scale + oy);
            d->drawLine(x1, y1, x2, y2, heatColor(1.0f));
            x1 = x2;
            y1 = y2;
        }

        // Current position marker (bright white dot with dark outline)
        d->fillCircle(x1, y1, 3, TFT_WHITE);
        d->drawCircle(x1, y1, 4, TFT_BLACK);
    } else {
        d->setTextSize(1);
        d->setCursor(86, VIEW_CY - 4);
        d->setTextColor(TFT_DARKGREY);
        d->print("Waiting...");
    }

    d->clearClipRect();

    // Status divider & 2-line telemetry footer
    d->drawFastHLine(0, STATUS_Y - 1, SCREEN_W, rgb565(60, 60, 70));
    d->setTextSize(1);

    d->setCursor(4, STATUS_Y + 3);
    d->setTextColor(TFT_CYAN);
    d->print(line1Left ? line1Left : "");

    if (line1Right && line1Right[0] != '\0') {
        int rLen = (int)strlen(line1Right);
        int rx = SCREEN_W - rLen * 6 - 4;
        if (rx < 122) rx = 122;
        d->setCursor(rx, STATUS_Y + 3);
        d->setTextColor(TFT_ORANGE);
        d->print(line1Right);
    }

    d->setCursor(4, STATUS_Y + 15);
    d->setTextColor(TFT_YELLOW);
    d->print(line2 ? line2 : "");

    if (!gSpriteReady) d->endWrite();
    flushTarget();
}
} // namespace

void Display::begin() {
    // M5GFX v0.3+ defaults Cardputer/Cardputer-Adv to landscape (rotation 0 => 240x135).
    // Only rotate if the display booted in portrait (older M5GFX v0.2 behavior).
    if (M5Cardputer.Display.width() < M5Cardputer.Display.height()) {
        M5Cardputer.Display.setRotation(1);
    }
    M5Cardputer.Display.setTextSize(1);

    if (!gCanvas) {
        gCanvas = new M5Canvas(&M5Cardputer.Display);
    }
    if (gCanvas) {
        gCanvas->setColorDepth(8); // 32.4KB vs 64.8KB: saves SRAM & 2x faster SPI push
        gCanvas->setPsram(false);
        gSpriteReady = (gCanvas->createSprite(SCREEN_W, SCREEN_H) != nullptr);
        if (gSpriteReady) {
            gCanvas->setTextSize(1);
        }
    }
    clear();
}

void Display::clear() {
    LovyanGFX* d = getTarget();
    d->fillScreen(TFT_BLACK);
    flushTarget();
}

void Display::drawCalibrating(int percent, const char* msg) {
    LovyanGFX* d = getTarget();
    d->fillScreen(TFT_BLACK);
    d->setTextSize(1);
    d->setTextColor(TFT_CYAN);
    d->setCursor(16, 22);
    d->print("IMU Calibration");

    d->setTextColor(TFT_YELLOW);
    d->setCursor(16, 42);
    d->print(msg ? msg : "Keep device STILL!");

    int barX = 16, barY = 66, barW = 208, barH = 14;
    d->drawRect(barX, barY, barW, barH, TFT_WHITE);
    if (percent < 0) percent = 0;
    if (percent > 100) percent = 100;
    int fillW = ((barW - 4) * percent) / 100;
    if (fillW > 0) {
        d->fillRect(barX + 2, barY + 2, fillW, barH - 4, TFT_GREEN);
    }

    d->setTextColor(TFT_LIGHTGREY);
    d->setCursor(16, 90);
    d->printf("Progress: %d%%", percent);
    flushTarget();
}

void Display::drawProcessing(const char* msg) {
    LovyanGFX* d = getTarget();
    d->fillScreen(TFT_BLACK);
    d->setTextSize(1);
    d->setTextColor(TFT_CYAN);
    d->setCursor(16, 48);
    d->print("Offline Optimization");
    d->setTextColor(TFT_YELLOW);
    d->setCursor(16, 68);
    d->print(msg ? msg : "Computing trajectory...");
    flushTarget();
}

void Display::drawIdle(bool imuOk, bool sdOk, int fileCount, float batteryV,
                       const char* modeName, const char* lastSaved) {
    LovyanGFX* d = getTarget();
    d->fillScreen(TFT_BLACK);
    d->setTextSize(1);

    d->setCursor(6, 6);
    d->setTextColor(TFT_CYAN);
    d->print("Cardputer IMU 3D Tracker v2");
    d->drawFastHLine(0, 18, SCREEN_W, rgb565(50, 70, 90));

    d->setCursor(6, 24);
    d->setTextColor(imuOk ? TFT_GREEN : TFT_RED);
    d->printf("IMU: %-4s", imuOk ? "OK" : "N/A");
    d->setCursor(92, 24);
    d->setTextColor(sdOk ? TFT_GREEN : TFT_RED);
    d->printf("SD: %s (%d)", sdOk ? "OK" : "N/A", fileCount);

    d->setCursor(6, 38);
    d->setTextColor(TFT_YELLOW);
    d->printf("Bat: %.2fV", batteryV);
    d->setCursor(92, 38);
    d->setTextColor(TFT_MAGENTA);
    d->printf("Mode: %s", modeName ? modeName : "PDR");

    if (lastSaved && lastSaved[0] != '\0') {
        d->setCursor(6, 52);
        d->setTextColor(TFT_LIGHTGREY);
        d->printf("%s", lastSaved);
    }

    d->drawFastHLine(0, 66, SCREEN_W, rgb565(50, 50, 60));

    d->setTextColor(TFT_GREEN);
    d->setCursor(6, 73);
    d->print("[R] Record   [P] Playback");
    d->setTextColor(TFT_WHITE);
    d->setCursor(6, 87);
    d->print("[M] Mode     [C] Calibrate");
    d->setTextColor(TFT_DARKGREY);
    d->setCursor(6, 104);
    d->print("View: Arrows/2468  [T] Top/3D");
    d->setCursor(6, 118);
    d->print("Play: [O]Opt [L]Loop [M]Mode");

    flushTarget();
}

void Display::drawRecording(const float* xs, const float* ys, const float* zs, int count,
                            float yaw, float pitch, const float range[6],
                            int elapsedSec, const char* modeTag, const char* status,
                            int steps, float distM) {
    char l1L[36], l1R[24], l2[48];
    snprintf(l1L, sizeof(l1L), "REC %02d:%02d [%s]",
             elapsedSec / 60, elapsedSec % 60, modeTag ? modeTag : "PDR");
    snprintf(l1R, sizeof(l1R), "%s", status ? status : "");

    if (count > 0) {
        if (steps > 0 || (modeTag && modeTag[0] == 'P')) {
            snprintf(l2, sizeof(l2), "D:%.1fm St:%d (%.1f,%.1f,%.1f)",
                     distM, steps, xs[count - 1], ys[count - 1], zs[count - 1]);
        } else {
            snprintf(l2, sizeof(l2), "X:%.2f Y:%.2f Z:%.2f D:%.1fm",
                     xs[count - 1], ys[count - 1], zs[count - 1], distM);
        }
    } else {
        snprintf(l2, sizeof(l2), "Initializing...");
    }

    drawTrajectory3D(xs, ys, zs, count, count, yaw, pitch, range, l1L, l1R, l2);
}

void Display::drawPlayback(const float* xs, const float* ys, const float* zs, int count,
                           int currentIdx, float yaw, float pitch, const float range[6],
                           float curSec, float totalSec, const char* tag,
                           float distM, int steps) {
    char l1L[36], l1R[28], l2[48];
    int cs = (int)curSec;
    int ts = (int)totalSec;
    snprintf(l1L, sizeof(l1L), "PL %02d:%02d/%02d:%02d",
             cs / 60, cs % 60, ts / 60, ts % 60);
    snprintf(l1R, sizeof(l1R), "%s", tag ? tag : "");

    int idx = (currentIdx > 0 && currentIdx <= count) ? (currentIdx - 1) : (count - 1);
    if (idx >= 0) {
        if (steps > 0) {
            snprintf(l2, sizeof(l2), "D:%.1fm St:%d (%.1f,%.1f,%.1f)",
                     distM, steps, xs[idx], ys[idx], zs[idx]);
        } else {
            snprintf(l2, sizeof(l2), "X:%.2f Y:%.2f Z:%.2f D:%.1fm",
                     xs[idx], ys[idx], zs[idx], distM);
        }
    } else {
        snprintf(l2, sizeof(l2), "Empty recording");
    }

    drawTrajectory3D(xs, ys, zs, count, currentIdx, yaw, pitch, range, l1L, l1R, l2);
}

void Display::drawFileList(const char* const* names, int count, int selection) {
    LovyanGFX* d = getTarget();
    d->fillScreen(TFT_BLACK);
    d->setTextSize(1);
    d->setCursor(6, 5);
    d->setTextColor(TFT_CYAN);
    d->printf("Recordings (%d) [Enter:Play P:Back]", count);
    d->drawFastHLine(0, 16, SCREEN_W, rgb565(50, 70, 90));

    constexpr int VISIBLE_ROWS = 7;
    int startRow = 0;
    if (selection >= VISIBLE_ROWS) {
        startRow = selection - VISIBLE_ROWS + 1;
    }

    for (int row = 0; row < VISIBLE_ROWS && (startRow + row) < count; row++) {
        int i = startRow + row;
        int y = 22 + row * 15;
        if (i == selection) {
            d->fillRect(2, y - 2, SCREEN_W - 4, 13, TFT_WHITE);
            d->setTextColor(TFT_BLACK);
            d->setCursor(6, y);
            d->printf("> %s", names[i]);
        } else {
            d->setTextColor(TFT_WHITE);
            d->setCursor(6, y);
            d->printf("  %s", names[i]);
        }
    }

    if (count == 0) {
        d->setTextColor(TFT_DARKGREY);
        d->setCursor(6, 40);
        d->print("No .BIN files found on SD");
    }

    flushTarget();
}

void Display::drawError(const char* msg) {
    LovyanGFX* d = getTarget();
    d->fillScreen(TFT_RED);
    d->setTextSize(1);
    d->setCursor(10, VIEW_CY - 4);
    d->setTextColor(TFT_WHITE);
    d->printf("ERROR: %s", msg ? msg : "Unknown");
    flushTarget();
}
