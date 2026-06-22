#include "Display.h"
#include <M5Cardputer.h>

static constexpr int VIEW_W = 240;
static constexpr int VIEW_H = 135;
static constexpr int STATUS_H = 22;
static constexpr int VIEW_BOT = VIEW_H - STATUS_H;
static constexpr int VIEW_AREA_H = VIEW_BOT;
static constexpr int ZBAR_W = 28;
static constexpr int XY_W = VIEW_W - ZBAR_W - 4;

void Display::begin() {
    M5Cardputer.Display.setRotation(1);
    M5Cardputer.Display.setColorDepth(16);
    M5Cardputer.Display.setTextSize(1);
}

void Display::clear() {
    M5Cardputer.Display.fillScreen(TFT_BLACK);
}

void Display::drawError(const char* msg) {
    M5Cardputer.Display.fillScreen(TFT_RED);
    M5Cardputer.Display.setTextColor(TFT_WHITE, TFT_RED);
    M5Cardputer.Display.setCursor(4, VIEW_H / 2 - 8);
    M5Cardputer.Display.print(msg);
}

void Display::drawIdle(bool imuOk, bool sdOk, int fileCount, float batteryV) {
    M5Cardputer.Display.fillScreen(TFT_BLACK);
    M5Cardputer.Display.setTextColor(TFT_CYAN);
    M5Cardputer.Display.setCursor(8, 8);
    M5Cardputer.Display.print("3D Tracker");

    M5Cardputer.Display.setTextColor(TFT_WHITE, TFT_BLACK);
    M5Cardputer.Display.setCursor(8, 32);
    M5Cardputer.Display.print("[R] Start Recording");
    M5Cardputer.Display.setCursor(8, 50);
    M5Cardputer.Display.print("[P] Playback Trajectory");

    M5Cardputer.Display.setCursor(8, 76);
    M5Cardputer.Display.setTextColor(imuOk ? TFT_GREEN : TFT_RED);
    M5Cardputer.Display.printf("IMU: %s", imuOk ? "OK" : "N/A");

    M5Cardputer.Display.setCursor(8, 92);
    M5Cardputer.Display.setTextColor(sdOk ? TFT_GREEN : TFT_RED);
    M5Cardputer.Display.printf("SD: %s", sdOk ? "Ready" : "N/A");

    M5Cardputer.Display.setCursor(120, 76);
    M5Cardputer.Display.setTextColor(TFT_YELLOW);
    M5Cardputer.Display.printf("Files: %d", fileCount);

    M5Cardputer.Display.setCursor(120, 92);
    M5Cardputer.Display.printf("Bat: %.1fV", batteryV);
}

static uint16_t heightColor(float z, float minZ, float maxZ) {
    float range = maxZ - minZ;
    if (range < 0.001f) return TFT_GREEN;
    float t = (z - minZ) / range;
    if (t < 0.25f) return M5Cardputer.Display.color565(0, t * 1020, 255);
    if (t < 0.5f)  return M5Cardputer.Display.color565(0, 255, 255 - (t - 0.25f) * 1020);
    if (t < 0.75f) return M5Cardputer.Display.color565((t - 0.5f) * 1020, 255, 0);
    return M5Cardputer.Display.color565(255, 255 - (t - 0.75f) * 1020, 0);
}

void Display::drawRecording(const float* pathX, const float* pathY, const float* pathZ,
                             int count, int elapsedSec,
                             float minX, float maxX, float minY, float maxY,
                             float minZ, float maxZ) {
    M5Cardputer.Display.fillRect(0, 0, XY_W, VIEW_AREA_H, TFT_BLACK);
    M5Cardputer.Display.fillRect(XY_W + 2, 0, ZBAR_W + 12, VIEW_AREA_H, TFT_BLACK);

    if (count > 1) {
        float rangeX = maxX - minX;
        float rangeY = maxY - minY;
        if (rangeX < 0.01f) rangeX = 0.01f;
        if (rangeY < 0.01f) rangeY = 0.01f;

        const int margin = 4;
        const int drawW = XY_W - margin * 2;
        const int drawH = VIEW_AREA_H - margin * 2;
        const float scale = fminf(drawW / rangeX, drawH / rangeY);
        const float ox = (float)margin + (drawW - scale * rangeX) * 0.5f;
        const float oy = (float)margin + (drawH - scale * rangeY) * 0.5f;

        int prevX = -1, prevY = -1;
        for (int i = 0; i < count; i++) {
            int sx = (int)(ox + (pathX[i] - minX) * scale);
            int sy = (int)(oy + (pathY[i] - minY) * scale);
            sy = VIEW_AREA_H - 1 - sy;
            if (prevX >= 0) {
                M5Cardputer.Display.drawLine(prevX, prevY, sx, sy,
                    heightColor(pathZ[i], minZ, maxZ));
            }
            prevX = sx; prevY = sy;
        }
        M5Cardputer.Display.fillCircle(prevX, prevY, 3, TFT_RED);
    }

    float cz = count > 0 ? pathZ[count - 1] : 0;
    int bx = XY_W + 4, by = 2, bh = VIEW_AREA_H - 4;
    M5Cardputer.Display.drawRect(bx, by, ZBAR_W, bh, TFT_DARKGREY);
    float zr = maxZ - minZ;
    if (zr < 0.01f) zr = 0.01f;
    int zPos = by + (int)((1.0f - (cz - minZ) / zr) * (bh - 3));
    M5Cardputer.Display.fillCircle(bx + ZBAR_W / 2, zPos, 4, TFT_RED);
    M5Cardputer.Display.setTextSize(1);
    M5Cardputer.Display.setTextColor(TFT_WHITE, TFT_BLACK);
    char buf[8];
    snprintf(buf, sizeof(buf), "%.1f", maxZ);
    M5Cardputer.Display.setCursor(bx, by);
    M5Cardputer.Display.print(buf);
    snprintf(buf, sizeof(buf), "%.1f", minZ);
    M5Cardputer.Display.setCursor(bx, by + bh - 10);
    M5Cardputer.Display.print(buf);

    char left[28];
    snprintf(left, sizeof(left), "REC %02d:%02d  N=%d",
             elapsedSec / 60, elapsedSec % 60, count);
    int sbY = VIEW_BOT;
    M5Cardputer.Display.fillRect(0, sbY, VIEW_W, STATUS_H, TFT_NAVY);
    M5Cardputer.Display.drawFastHLine(0, sbY, VIEW_W, TFT_BLUE);
    M5Cardputer.Display.setTextColor(TFT_WHITE, TFT_NAVY);
    M5Cardputer.Display.setCursor(4, sbY + 5);
    M5Cardputer.Display.print(left);
    M5Cardputer.Display.setCursor(VIEW_W - M5Cardputer.Display.textWidth("[R] Stop") - 4, sbY + 5);
    M5Cardputer.Display.print("[R] Stop");
}

void Display::drawPlayback(const float* pathX, const float* pathY, const float* pathZ,
                            int count, int currentIdx, int elapsedSec,
                            float minX, float maxX, float minY, float maxY,
                            float minZ, float maxZ) {
    M5Cardputer.Display.fillRect(0, 0, XY_W, VIEW_AREA_H, TFT_BLACK);
    M5Cardputer.Display.fillRect(XY_W + 2, 0, ZBAR_W + 12, VIEW_AREA_H, TFT_BLACK);

    if (currentIdx > 1) {
        float rangeX = maxX - minX;
        float rangeY = maxY - minY;
        if (rangeX < 0.01f) rangeX = 0.01f;
        if (rangeY < 0.01f) rangeY = 0.01f;

        const int margin = 4;
        const int drawW = XY_W - margin * 2;
        const int drawH = VIEW_AREA_H - margin * 2;
        const float scale = fminf(drawW / rangeX, drawH / rangeY);
        const float ox = (float)margin + (drawW - scale * rangeX) * 0.5f;
        const float oy = (float)margin + (drawH - scale * rangeY) * 0.5f;

        int prevX = -1, prevY = -1;
        for (int i = 0; i < currentIdx; i++) {
            int sx = (int)(ox + (pathX[i] - minX) * scale);
            int sy = (int)(oy + (pathY[i] - minY) * scale);
            sy = VIEW_AREA_H - 1 - sy;
            if (prevX >= 0) {
                M5Cardputer.Display.drawLine(prevX, prevY, sx, sy,
                    heightColor(pathZ[i], minZ, maxZ));
            }
            prevX = sx; prevY = sy;
        }
        M5Cardputer.Display.fillCircle(prevX, prevY, 3, TFT_RED);
    }

    float cz = currentIdx > 0 ? pathZ[currentIdx - 1] : 0;
    int bx = XY_W + 4, by = 2, bh = VIEW_AREA_H - 4;
    M5Cardputer.Display.drawRect(bx, by, ZBAR_W, bh, TFT_DARKGREY);
    float zr = maxZ - minZ;
    if (zr < 0.01f) zr = 0.01f;
    int zPos = by + (int)((1.0f - (cz - minZ) / zr) * (bh - 3));
    M5Cardputer.Display.fillCircle(bx + ZBAR_W / 2, zPos, 4, TFT_RED);
    M5Cardputer.Display.setTextSize(1);
    M5Cardputer.Display.setTextColor(TFT_WHITE, TFT_BLACK);
    char buf[8];
    snprintf(buf, sizeof(buf), "%.1f", maxZ);
    M5Cardputer.Display.setCursor(bx, by);
    M5Cardputer.Display.print(buf);
    snprintf(buf, sizeof(buf), "%.1f", minZ);
    M5Cardputer.Display.setCursor(bx, by + bh - 10);
    M5Cardputer.Display.print(buf);

    int totalSec = count * 20 / 1000;
    char left[28];
    snprintf(left, sizeof(left), "PLAY %02d:%02d/%02d:%02d",
             elapsedSec / 60, elapsedSec % 60, totalSec / 60, totalSec % 60);
    int sbY = VIEW_BOT;
    M5Cardputer.Display.fillRect(0, sbY, VIEW_W, STATUS_H, TFT_NAVY);
    M5Cardputer.Display.drawFastHLine(0, sbY, VIEW_W, TFT_BLUE);
    M5Cardputer.Display.setTextColor(TFT_WHITE, TFT_NAVY);
    M5Cardputer.Display.setCursor(4, sbY + 5);
    M5Cardputer.Display.print(left);
    M5Cardputer.Display.setCursor(VIEW_W - M5Cardputer.Display.textWidth("[P] Exit") - 4, sbY + 5);
    M5Cardputer.Display.print("[P] Exit");
}

void Display::drawFileList(const char* const* names, int count, int selection) {
    M5Cardputer.Display.fillScreen(TFT_BLACK);
    M5Cardputer.Display.setTextColor(TFT_CYAN);
    M5Cardputer.Display.setCursor(4, 4);
    M5Cardputer.Display.print("Select File:");
    M5Cardputer.Display.drawFastHLine(0, 16, VIEW_W, TFT_DARKGREY);

    int start = (selection / 5) * 5;
    int end = start + 5;
    if (end > count) end = count;

    for (int i = start; i < end; i++) {
        int y = 22 + (i - start) * 20;
        if (i == selection) {
            M5Cardputer.Display.fillRect(0, y, VIEW_W, 18, TFT_BLUE);
            M5Cardputer.Display.setTextColor(TFT_WHITE, TFT_BLUE);
        } else {
            M5Cardputer.Display.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
        }
        M5Cardputer.Display.setCursor(8, y + 2);
        M5Cardputer.Display.printf("%d. %s", i + 1, names[i]);
    }

    M5Cardputer.Display.setTextColor(TFT_WHITE, TFT_BLACK);
    M5Cardputer.Display.setCursor(4, VIEW_H - 12);
    M5Cardputer.Display.print("[Enter] Select  [P] Cancel");
}
