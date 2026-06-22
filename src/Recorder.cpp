#include "Recorder.h"
#include <M5Cardputer.h>
#include <SPI.h>

bool Recorder::begin(int csPin) {
    SPI.begin(M5.getPin(m5::sd_spi_sclk),
              M5.getPin(m5::sd_spi_miso),
              M5.getPin(m5::sd_spi_mosi),
              csPin);
    sdReady = SD.begin(csPin, SPI, 25000000);
    if (sdReady) findNextIndex();
    return sdReady;
}

bool Recorder::isReady() const { return sdReady; }

void Recorder::findNextIndex() {
    nextFileIndex = 1;
    File root = SD.open("/");
    if (!root) return;
    File f;
    while ((f = root.openNextFile())) {
        const char* n = f.name();
        if (n[0] == 'T' && n[1] == 'R' && n[2] == 'A' && n[3] == 'J' && n[4] == '_') {
            int idx = atoi(n + 5);
            if (idx >= nextFileIndex) nextFileIndex = idx + 1;
        }
        f.close();
        if (nextFileIndex > 999) { nextFileIndex = 1; break; }
    }
    root.close();
}

bool Recorder::startRecording() {
    if (!sdReady || recording) return false;
    char path[24];
    snprintf(path, sizeof(path), "/TRAJ_%03d.BIN", nextFileIndex);
    recFile = SD.open(path, FILE_WRITE);
    if (!recFile) return false;

    Header h = {MAGIC, VERSION, SAMPLE_RATE, 0, 0};
    recFile.write((uint8_t*)&h, sizeof(Header));
    sampleCount = 0;
    recording = true;
    return true;
}

bool Recorder::addSample(uint32_t t_ms, float ax, float ay, float az,
                          float gx, float gy, float gz,
                          float px, float py, float pz) {
    if (!recording) return false;
    uint8_t buf[40];
    memcpy(buf, &t_ms, 4);
    memcpy(buf + 4, &ax, 4);  memcpy(buf + 8, &ay, 4);  memcpy(buf + 12, &az, 4);
    memcpy(buf + 16, &gx, 4); memcpy(buf + 20, &gy, 4); memcpy(buf + 24, &gz, 4);
    memcpy(buf + 28, &px, 4); memcpy(buf + 32, &py, 4); memcpy(buf + 36, &pz, 4);
    if (recFile.write(buf, 40) != 40) return false;
    sampleCount++;
    return true;
}

void Recorder::stopRecording() {
    if (!recording) return;
    recording = false;
    recFile.seek(0);
    Header h = {MAGIC, VERSION, SAMPLE_RATE, sampleCount, 0};
    recFile.write((uint8_t*)&h, sizeof(Header));
    recFile.close();
    if (++nextFileIndex > 999) nextFileIndex = 1;
}

bool Recorder::isRecording() const { return recording; }
uint32_t Recorder::getRecordedCount() const { return sampleCount; }

int Recorder::listFiles(FileEntry* files, int maxFiles) {
    if (!sdReady) return 0;
    int count = 0;
    File root = SD.open("/");
    if (!root) return 0;
    File f;
    while ((f = root.openNextFile()) && count < maxFiles) {
        if (!f.isDirectory()) {
            const char* n = f.name();
            int len = strlen(n);
            if (len > 4 && n[len-4] == '.' &&
                (n[len-3] == 'B' || n[len-3] == 'b') &&
                (n[len-2] == 'I' || n[len-2] == 'i') &&
                (n[len-1] == 'N' || n[len-1] == 'n')) {
                strncpy(files[count].name, n, 31);
                files[count].name[31] = 0;
                files[count].size = f.size();
                count++;
            }
        }
        f.close();
    }
    root.close();
    return count;
}

bool Recorder::openPlayback(const char* filename) {
    if (!sdReady) return false;
    closePlayback();
    char path[32];
    snprintf(path, sizeof(path), "/%s", filename);
    pbFile = SD.open(path, FILE_READ);
    if (!pbFile) return false;

    Header h;
    if (pbFile.read((uint8_t*)&h, sizeof(Header)) != sizeof(Header)) goto fail;
    if (h.magic != MAGIC || h.sampleCount == 0) goto fail;
    pbTotalSamples = h.sampleCount;
    pbReadSamples = 0;
    return true;

fail:
    pbFile.close();
    return false;
}

bool Recorder::readNextSample(Sample& s) {
    if (!pbFile || pbReadSamples >= pbTotalSamples) return false;
    uint8_t buf[40];
    if (pbFile.read(buf, 40) != 40) return false;
    memcpy(&s.timestamp, buf, 4);
    memcpy(&s.ax, buf + 4, 4);   memcpy(&s.ay, buf + 8, 4);   memcpy(&s.az, buf + 12, 4);
    memcpy(&s.gx, buf + 16, 4);  memcpy(&s.gy, buf + 20, 4);  memcpy(&s.gz, buf + 24, 4);
    memcpy(&s.px, buf + 28, 4);  memcpy(&s.py, buf + 32, 4);  memcpy(&s.pz, buf + 36, 4);
    pbReadSamples++;
    return true;
}

void Recorder::closePlayback() {
    if (pbFile) pbFile.close();
    pbTotalSamples = 0;
    pbReadSamples = 0;
}

uint32_t Recorder::getPlaybackCount() const { return pbReadSamples; }
uint32_t Recorder::getPlaybackTotal() const { return pbTotalSamples; }
