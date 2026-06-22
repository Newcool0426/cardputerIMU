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

static void drawAxisFrame(float yaw, float pitch, float scale, float ox, float oy,
                          const float range[6]) {
    auto& d = M5Cardputer.Display;

    float mnX = range[0], mxX = range[1];
    float mnY = range[2], mxY = range[3];
    float mnZ = range[4], mxZ = range[5];

    float rX = mxX - mnX; if (rX < 0.001f) rX = 0.001f;
    float rY = mxY - mnY; if (rY < 0.001f) rY = 0.001f;
    float rZ = mxZ - mnZ; if (rZ < 0.001f) rZ = 0.001f;
    if (scale < 0.5f) return;

    auto axProj = [&](float x, float y, float z, int& sx, int& sy) {
        float px, py;
        project(x, y, z, yaw, pitch, px, py);
        sx = (int)(px * scale + ox);
        sy = (int)(py * scale + oy);
    };

    int oX, oY, xX, xY, yX, yY, zX, zY;
    axProj(mnX, mnY, mnZ, oX, oY);
    axProj(mxX, mnY, mnZ, xX, xY);
    axProj(mnX, mxY, mnZ, yX, yY);
    axProj(mnX, mnY, mxZ, zX, zY);

    float aXx = (float)(xX - oX), aXy = (float)(xY - oY);
    float aYx = (float)(yX - oX), aYy = (float)(yY - oY);
    float aZx = (float)(zX - oX), aZy = (float)(zY - oY);

    float lX = aXx*aXx + aXy*aXy;
    float lY = aYx*aYx + aYy*aYy;
    float lZ = aZx*aZx + aZy*aZy;
    if (lX < 9.0f && lY < 9.0f && lZ < 9.0f) return;

    auto niceStep = [](float range) -> float {
        if (range < 0.001f) return 0.0f;
        float mag = powf(10.0f, floorf(log10f(range)));
        float res = range / mag;
        if (res < 1.5f) return 0.2f * mag;
        if (res < 3.5f) return 0.5f * mag;
        if (res < 7.5f) return 1.0f * mag;
        return 2.0f * mag;
    };

    float sX = niceStep(rX);
    float sY = niceStep(rY);
    float sZ = niceStep(rZ);

    uint16_t gridCol = rgb565(50, 50, 50);
    if (sX > 0.0f && sY > 0.0f) {
        int g1x, g1y, g2x, g2y;
        for (float v = sX; v < rX - sX * 0.4f; v += sX) {
            axProj(mnX + v, mnY, mnZ, g1x, g1y);
            axProj(mnX + v, mxY, mnZ, g2x, g2y);
            d.drawLine(g1x, g1y, g2x, g2y, gridCol);
        }
        for (float v = sY; v < rY - sY * 0.4f; v += sY) {
            axProj(mnX, mnY + v, mnZ, g1x, g1y);
            axProj(mxX, mnY + v, mnZ, g2x, g2y);
            d.drawLine(g1x, g1y, g2x, g2y, gridCol);
        }
    }

    auto perp = [](float dx, float dy, float& nx, float& ny) {
        float len = sqrtf(dx*dx + dy*dy);
        if (len < 0.5f) { nx = 0.0f; ny = -1.0f; return; }
        nx = -dy / len;
        ny = dx / len;
    };

    float pXx, pXy, pYx, pYy, pZx, pZy;
    perp(aXx, aXy, pXx, pXy);
    perp(aYx, aYy, pYx, pYy);
    perp(aZx, aZy, pZx, pZy);

    d.drawLine(oX, oY, xX, xY, TFT_RED);
    d.drawLine(oX, oY, yX, yY, TFT_GREEN);
    d.drawLine(oX, oY, zX, zY, TFT_BLUE);

    uint16_t labCol = rgb565(180, 180, 180);
    const int tw = 3;

    if (sX > 0.0f) {
        for (float v = mnX + sX; v < mxX - sX * 0.4f; v += sX) {
            int tx, ty;
            axProj(v, mnY, mnZ, tx, ty);
            d.drawLine(tx - (int)(pXx * tw), ty - (int)(pXy * tw),
                       tx + (int)(pXx * tw), ty + (int)(pXy * tw), TFT_RED);
            int lx = tx + (int)(pXx * (tw + 2));
            int ly = ty + (int)(pXy * (tw + 2)) - 4;
            if (lx >= 0 && lx < SCREEN_W - 30 && ly >= VIEW_TOP && ly < STATUS_Y - 8) {
                d.setTextColor(labCol, TFT_BLACK);
                d.setCursor(lx, ly);
                d.printf("%.1f", v);
            }
        }
    }

    if (sY > 0.0f) {
        for (float v = mnY + sY; v < mxY - sY * 0.4f; v += sY) {
            int tx, ty;
            axProj(mnX, v, mnZ, tx, ty);
            d.drawLine(tx - (int)(pYx * tw), ty - (int)(pYy * tw),
                       tx + (int)(pYx * tw), ty + (int)(pYy * tw), TFT_GREEN);
            int lx = tx + (int)(pYx * (tw + 2));
            int ly = ty + (int)(pYy * (tw + 2)) - 4;
            if (lx >= 0 && lx < SCREEN_W - 30 && ly >= VIEW_TOP && ly < STATUS_Y - 8) {
                d.setTextColor(labCol, TFT_BLACK);
                d.setCursor(lx, ly);
                d.printf("%.1f", v);
            }
        }
    }

    if (sZ > 0.0f) {
        for (float v = mnZ + sZ; v < mxZ - sZ * 0.4f; v += sZ) {
            int tx, ty;
            axProj(mnX, mnY, v, tx, ty);
            d.drawLine(tx - (int)(pZx * tw), ty - (int)(pZy * tw),
                       tx + (int)(pZx * tw), ty + (int)(pZy * tw), TFT_BLUE);
            int lx = tx + (int)(pZx * (tw + 2));
            int ly = ty + (int)(pZy * (tw + 2)) - 4;
            if (lx >= 0 && lx < SCREEN_W - 30 && ly >= VIEW_TOP && ly < STATUS_Y - 8) {
                d.setTextColor(labCol, TFT_BLACK);
                d.setCursor(lx, ly);
                d.printf("%.1f", v);
            }
        }
    }

    d.setTextColor(TFT_RED, TFT_BLACK);
    d.setCursor(xX + 3, xY - 5);
    d.print("X");
    d.setTextColor(TFT_GREEN, TFT_BLACK);
    d.setCursor(yX + 3, yY - 5);
    d.print("Y");
    d.setTextColor(TFT_BLUE, TFT_BLACK);
    d.setCursor(zX + 3, zY - 5);
    d.print("Z");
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

        float mnX = xs[0], mxX = xs[0];
        float mnY = ys[0], mxY = ys[0];
        float mnZ = zs[0], mxZ = zs[0];
        for (int i = 1; i < count; i++) {
            if (xs[i] < mnX) mnX = xs[i];
            if (xs[i] > mxX) mxX = xs[i];
            if (ys[i] < mnY) mnY = ys[i];
            if (ys[i] > mxY) mxY = ys[i];
            if (zs[i] < mnZ) mnZ = zs[i];
            if (zs[i] > mxZ) mxZ = zs[i];
        }
        float visRange[6] = {mnX, mxX, mnY, mxY, mnZ, mxZ};
        drawAxisFrame(yaw, pitch, scale, ox, oy, visRange);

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
