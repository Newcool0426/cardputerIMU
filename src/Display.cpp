#include "Display.h"
#include <M5Cardputer.h>
#include <cmath>

static constexpr int SCREEN_W = 240;
static constexpr int SCREEN_H = 135;
static constexpr int VIEW_TOP = 4;
static constexpr int VIEW_BOT = 106;
static constexpr int VIEW_CX = 120;
static constexpr int VIEW_CY = (VIEW_TOP + VIEW_BOT) / 2;
static constexpr int STATUS_Y = 106;
static constexpr int AXIS_SIZE = 14;
static constexpr int MAX_DRAW_LINES = 500;

static uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b) {
    return ((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3);
}

static uint16_t heatColor(float t) {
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

static void project(float wx, float wy, float wz, float yaw, float pitch,
                    float& sx, float& sy) {
    float cy = cosf(yaw), sy_ = sinf(yaw);
    float cp = cosf(pitch), sp = sinf(pitch);
    float rx = wx * cy + wz * sy_;
    float ry = wy;
    float rz = -wx * sy_ + wz * cy;
    float tx = rx;
    float ty = ry * cp - rz * sp;
    sx = tx;
    sy = -ty;
}

static void fitScale(const float* xs, const float* ys, const float* zs, int count,
                     float yaw, float pitch, float& scale, float& ox, float& oy) {
    if (count < 2) { scale = 1.0f; ox = VIEW_CX; oy = VIEW_CY; return; }
    float mnX = 1e10f, mxX = -1e10f, mnY = 1e10f, mxY = -1e10f;
    for (int i = 0; i < count; i++) {
        float sx, sy;
        project(xs[i], ys[i], zs[i], yaw, pitch, sx, sy);
        if (sx < mnX) mnX = sx; if (sx > mxX) mxX = sx;
        if (sy < mnY) mnY = sy; if (sy > mxY) mxY = sy;
    }
    float rX = mxX - mnX; if (rX < 0.01f) rX = 0.01f;
    float rY = mxY - mnY; if (rY < 0.01f) rY = 0.01f;
    float avW = (float)(SCREEN_W - 24);
    float avH = (float)(VIEW_BOT - VIEW_TOP - 6);
    float sX = avW / rX, sY = avH / rY;
    scale = (sX < sY) ? sX : sY;
    if (scale > 80.0f) scale = 80.0f;
    ox = VIEW_CX - (mnX + mxX) * 0.5f * scale;
    oy = VIEW_CY + (mnY + mxY) * 0.5f * scale;
}

static void drawAxis(float yaw, float pitch, float ox, float oy, float scale) {
    float pts[3][3] = {{1,0,0},{0,1,0},{0,0,1}};
    uint16_t cols[3] = {TFT_RED, TFT_GREEN, TFT_BLUE};
    int x0 = SCREEN_W - 20, y0 = VIEW_BOT - 4;
    for (int a = 0; a < 3; a++) {
        float sx, sy;
        project(pts[a][0] * AXIS_SIZE, pts[a][1] * AXIS_SIZE, pts[a][2] * AXIS_SIZE,
                yaw, pitch, sx, sy);
        int ex = x0 + (int)(sx * 0.4f);
        int ey = y0 + (int)(sy * 0.4f);
        M5Cardputer.Display.drawLine(x0, y0, ex, ey, cols[a]);
    }
    M5Cardputer.Display.drawPixel(x0, y0, TFT_WHITE);
}

void Display::begin() {
    M5Cardputer.Display.setRotation(1);
    M5Cardputer.Display.setTextSize(1);
    clear();
}

void Display::clear() {
    M5Cardputer.Display.fillScreen(TFT_BLACK);
}

void Display::drawIdle(bool imuOk, bool sdOk, int fileCount, float batteryV) {
    M5Cardputer.Display.fillScreen(TFT_BLACK);
    M5Cardputer.Display.setCursor(4, 10);
    M5Cardputer.Display.setTextColor(TFT_CYAN);
    M5Cardputer.Display.printf("Cardputer IMU Tracker");

    M5Cardputer.Display.setCursor(4, 28);
    M5Cardputer.Display.setTextColor(imuOk ? TFT_GREEN : TFT_RED);
    M5Cardputer.Display.printf("IMU: %s", imuOk ? "OK" : "N/A");
    M5Cardputer.Display.setCursor(4, 40);
    M5Cardputer.Display.setTextColor(sdOk ? TFT_GREEN : TFT_RED);
    M5Cardputer.Display.printf("SD:  %s (%d files)", sdOk ? "OK" : "N/A", fileCount);
    M5Cardputer.Display.setCursor(4, 52);
    M5Cardputer.Display.setTextColor(TFT_YELLOW);
    M5Cardputer.Display.printf("Bat: %.2fV", batteryV);

    M5Cardputer.Display.setCursor(4, 72);
    M5Cardputer.Display.setTextColor(TFT_GREEN);
    M5Cardputer.Display.printf("R: Record");
    M5Cardputer.Display.setCursor(4, 84);
    M5Cardputer.Display.printf("P: Playback");
    M5Cardputer.Display.setCursor(4, 96);
    M5Cardputer.Display.setTextColor(TFT_DARKGREY);
    M5Cardputer.Display.printf("2/4/6/8: Rotate view");
}

static void drawTrajectory3D(const float* xs, const float* ys, const float* zs, int count,
                             int currentIdx, float yaw, float pitch, const float range[6],
                             const char* line1, const char* line2) {
    auto& d = M5Cardputer.Display;
    d.startWrite();

    d.fillRect(0, VIEW_TOP, SCREEN_W, VIEW_BOT - VIEW_TOP, TFT_BLACK);

    if (count >= 2) {
        float scale, ox, oy;
        fitScale(xs, ys, zs, count, yaw, pitch, scale, ox, oy);

        float minZ = range[4], maxZ = range[5];
        if (minZ >= maxZ) { minZ = maxZ - 0.01f; }

        int endIdx = (currentIdx > 0 && currentIdx <= count) ? currentIdx : count;
        int totalSegments = endIdx - 1;
        int step = (totalSegments > MAX_DRAW_LINES) ? (totalSegments / MAX_DRAW_LINES) : 1;

        for (int i = step; i < endIdx; i += step) {
            int prev = i - step;
            float s1x, s1y, s2x, s2y;
            project(xs[prev], ys[prev], zs[prev], yaw, pitch, s1x, s1y);
            project(xs[i], ys[i], zs[i], yaw, pitch, s2x, s2y);
            int x1 = (int)(s1x * scale + ox);
            int y1 = (int)(s1y * scale + oy);
            int x2 = (int)(s2x * scale + ox);
            int y2 = (int)(s2y * scale + oy);
            float t = (zs[i] - minZ) / (maxZ - minZ);
            d.drawLine(x1, y1, x2, y2, heatColor(t));
        }

        if (currentIdx > 0 && currentIdx <= count) {
            float sx, sy;
            project(xs[currentIdx-1], ys[currentIdx-1], zs[currentIdx-1], yaw, pitch, sx, sy);
            int px = (int)(sx * scale + ox);
            int py = (int)(sy * scale + oy);
            d.fillCircle(px, py, 3, TFT_WHITE);
        }

        drawAxis(yaw, pitch, ox, oy, scale);
    } else {
        d.setCursor(4, VIEW_CY - 4);
        d.setTextColor(TFT_DARKGREY);
        d.printf("No data");
    }

    d.fillRect(0, STATUS_Y, SCREEN_W, SCREEN_H - STATUS_Y, TFT_BLACK);
    d.setCursor(4, STATUS_Y + 2);
    d.setTextColor(TFT_CYAN);
    d.printf("%s", line1);
    if (line2) {
        d.setCursor(120, STATUS_Y + 2);
        d.printf("%s", line2);
    }
    if (currentIdx > 0) {
        d.setCursor(4, STATUS_Y + 11);
        d.setTextColor(TFT_YELLOW);
        d.printf("X:%.2f Y:%.2f Z:%.2f",
                 xs[currentIdx-1], ys[currentIdx-1], zs[currentIdx-1]);
    }

    d.endWrite();
}

void Display::drawRecording(const float* xs, const float* ys, const float* zs, int count,
                            int currentIdx, float yaw, float pitch,
                            const float range[6], int totalSamples, const char* status) {
    char buf1[32], buf2[32];
    int sec = (totalSamples * 20) / 1000;
    snprintf(buf1, sizeof(buf1), "REC %02d:%02d", sec / 60, sec % 60);
    snprintf(buf2, sizeof(buf2), "%s", status ? status : "");
    drawTrajectory3D(xs, ys, zs, count, currentIdx, yaw, pitch, range, buf1, buf2);
}

void Display::drawPlayback(const float* xs, const float* ys, const float* zs, int count,
                           int currentIdx, float yaw, float pitch,
                           const float range[6], int frame, int total, const char* status) {
    char buf1[32], buf2[32];
    int sec = (frame * 20) / 1000;
    int totalSec = (total * 20) / 1000;
    snprintf(buf1, sizeof(buf1), "PLAY %02d:%02d/%02d:%02d",
             sec / 60, sec % 60, totalSec / 60, totalSec % 60);
    snprintf(buf2, sizeof(buf2), "%s", status ? status : "");
    drawTrajectory3D(xs, ys, zs, count, currentIdx, yaw, pitch, range, buf1, buf2);
}

void Display::drawFileList(const char* const* names, int count, int selection) {
    auto& d = M5Cardputer.Display;
    d.fillScreen(TFT_BLACK);
    d.setCursor(4, 4);
    d.setTextColor(TFT_CYAN);
    d.printf("Select file [P:back]");
    for (int i = 0; i < count && i < 8; i++) {
        d.setCursor(4, 18 + i * 14);
        if (i == selection) {
            d.setTextColor(TFT_BLACK, TFT_WHITE);
            d.printf("> %s <", names[i]);
        } else {
            d.setTextColor(TFT_WHITE);
            d.printf(" %s", names[i]);
        }
    }
}

void Display::drawError(const char* msg) {
    auto& d = M5Cardputer.Display;
    d.fillScreen(TFT_RED);
    d.setCursor(4, VIEW_CY - 4);
    d.setTextColor(TFT_WHITE);
    d.printf("ERROR: %s", msg);
}
