#include "Recorder.h"
#include <SPI.h>
#include <M5Cardputer.h>
#include <cstring>

namespace {
// Dedicated HSPI (SPI3_HOST on ESP32-S3) avoids colliding with M5GFX Display SPI2_HOST
SPIClass gSdSpi(HSPI);
constexpr int CARDPUTER_SD_SCLK = 40;
constexpr int CARDPUTER_SD_MISO = 39;
constexpr int CARDPUTER_SD_MOSI = 14;
constexpr int CARDPUTER_SD_CS   = 12;
} // namespace

Recorder::Recorder() {}

bool Recorder::begin(int csPin) {
    int sclk = M5.getPin(m5::sd_spi_sclk);
    int miso = M5.getPin(m5::sd_spi_miso);
    int mosi = M5.getPin(m5::sd_spi_mosi);
    int cs   = (csPin >= 0) ? csPin : M5.getPin(m5::sd_spi_cs);

    if (sclk < 0) sclk = CARDPUTER_SD_SCLK;
    if (miso < 0) miso = CARDPUTER_SD_MISO;
    if (mosi < 0) mosi = CARDPUTER_SD_MOSI;
    if (cs   < 0) cs   = CARDPUTER_SD_CS;

    Serial.printf("[SD] Mounting pins SCK=%d MISO=%d MOSI=%d CS=%d\n", sclk, miso, mosi, cs);

    pinMode(cs, OUTPUT);
    digitalWrite(cs, HIGH);
    delay(20);

    static constexpr uint32_t FREQS[] = {10000000, 4000000, 1000000};

    // Pass 1: dedicated HSPI bus (clean separation from LCD SPI)
    gSdSpi.end();
    gSdSpi.begin(sclk, miso, mosi, cs);
    for (uint32_t freq : FREQS) {
        SD.end();
        delay(10);
        if (SD.begin(cs, gSdSpi, freq) && SD.cardType() != CARD_NONE) {
            Serial.printf("[SD] Mounted on HSPI @ %lu Hz (type=%u, %llu MB)\n",
                          (unsigned long)freq,
                          (unsigned)SD.cardType(),
                          (unsigned long long)(SD.cardSize() / (1024ULL * 1024ULL)));
            return true;
        }
    }

    // Pass 2: fallback to default SPI bus
    SD.end();
    gSdSpi.end();
    SPI.begin(sclk, miso, mosi, cs);
    for (uint32_t freq : FREQS) {
        SD.end();
        delay(10);
        if (SD.begin(cs, SPI, freq) && SD.cardType() != CARD_NONE) {
            Serial.printf("[SD] Mounted on SPI @ %lu Hz (type=%u, %llu MB)\n",
                          (unsigned long)freq,
                          (unsigned)SD.cardType(),
                          (unsigned long long)(SD.cardSize() / (1024ULL * 1024ULL)));
            return true;
        }
    }

    Serial.println("[SD] Mount failed on HSPI & SPI (check FAT32 format & seating)");
    return false;
}

void Recorder::end() {
    if (recFile) {
        stopRecording();
    }
    if (pbFile) {
        pbFile.close();
    }
}

bool Recorder::writeHeaderV2(File& f, const HeaderV2& h) {
    if (!f) return false;
    if (!f.seek(0)) return false;
    return f.write(reinterpret_cast<const uint8_t*>(&h), sizeof(HeaderV2)) == sizeof(HeaderV2);
}

bool Recorder::readPlaybackHeader(File& f) {
    if (!f) return false;
    uint32_t fileSize = f.size();
    if (fileSize < 8) return false;

    f.seek(0);
    uint32_t magic = 0;
    uint8_t version = 0;
    if (f.read(reinterpret_cast<uint8_t*>(&magic), sizeof(magic)) != sizeof(magic)) return false;
    if (f.read(&version, 1) != 1) return false;
    if (magic != MAGIC) return false;

    f.seek(0);
    if (version == VERSION_V2) {
        if (fileSize < sizeof(HeaderV2)) return false;
        if (f.read(reinterpret_cast<uint8_t*>(&pbHeader), sizeof(HeaderV2)) != sizeof(HeaderV2)) {
            return false;
        }
        pbVersion = VERSION_V2;
        pbDataOffset = sizeof(HeaderV2);
        uint32_t maxSamples = (fileSize - pbDataOffset) / sizeof(Sample);
        if (pbHeader.sampleCount == 0 || pbHeader.sampleCount > maxSamples) {
            pbHeader.sampleCount = maxSamples;
        }
        if (pbHeader.sampleRate == 0) pbHeader.sampleRate = 100;
        if (pbHeader.gRef < 0.85f || pbHeader.gRef > 1.15f) pbHeader.gRef = 1.0f;
        return true;
    } else if (version == VERSION_V1) {
        if (fileSize < sizeof(HeaderV1)) return false;
        HeaderV1 h1{};
        if (f.read(reinterpret_cast<uint8_t*>(&h1), sizeof(HeaderV1)) != sizeof(HeaderV1)) {
            return false;
        }
        pbVersion = VERSION_V1;
        pbDataOffset = sizeof(HeaderV1);
        uint32_t realSamples = (fileSize - pbDataOffset) / sizeof(SampleV1);

        pbHeader.magic = MAGIC;
        pbHeader.version = VERSION_V1;
        pbHeader.mode = 1; // legacy files were INS
        pbHeader.sampleRate = (h1.sampleRate > 0 && h1.sampleRate <= 1000) ? (uint16_t)h1.sampleRate : 50;
        pbHeader.sampleCount = realSamples;
        pbHeader.gRef = 1.0f;
        pbHeader.gyroBiasX = 0.0f;
        pbHeader.gyroBiasY = 0.0f;
        pbHeader.gyroBiasZ = 0.0f;
        return true;
    }

    return false;
}

bool Recorder::startRecording(uint8_t mode, uint16_t sampleRate, float gRef,
                              float gxBias, float gyBias, float gzBias) {
    if (recFile) stopRecording();

    int idx = 1;
    char path[64];
    while (idx < 999) {
        snprintf(path, sizeof(path), "/TRAJ_%03d.BIN", idx);
        if (!SD.exists(path)) break;
        idx++;
    }
    if (idx >= 999) return false;

    recFile = SD.open(path, FILE_WRITE);
    if (!recFile) return false;

    strncpy(recFilename, path, sizeof(recFilename) - 1);
    recFilename[sizeof(recFilename) - 1] = '\0';

    recHeader.magic = MAGIC;
    recHeader.version = VERSION_V2;
    recHeader.mode = mode;
    recHeader.sampleRate = sampleRate;
    recHeader.sampleCount = 0;
    recHeader.gRef = gRef;
    recHeader.gyroBiasX = gxBias;
    recHeader.gyroBiasY = gyBias;
    recHeader.gyroBiasZ = gzBias;

    recWrittenSamples = 0;
    writeBufCount = 0;

    if (!writeHeaderV2(recFile, recHeader)) {
        recFile.close();
        return false;
    }
    return true;
}

bool Recorder::writeSample(const Sample& s) {
    if (!recFile) return false;
    writeBuf[writeBufCount++] = s;
    if (writeBufCount >= WRITE_BUF_SAMPLES) {
        return flushBuffer();
    }
    return true;
}

bool Recorder::flushBuffer() {
    if (!recFile) return false;
    if (writeBufCount == 0) return true;
    size_t bytes = (size_t)writeBufCount * sizeof(Sample);
    size_t written = recFile.write(reinterpret_cast<const uint8_t*>(writeBuf), bytes);
    if (written != bytes) return false;
    recWrittenSamples += (uint32_t)writeBufCount;
    writeBufCount = 0;
    return true;
}

void Recorder::stopRecording() {
    if (!recFile) return;
    flushBuffer();
    recHeader.sampleCount = recWrittenSamples;
    writeHeaderV2(recFile, recHeader);
    recFile.flush();
    recFile.close();
    writeBufCount = 0;
}

bool Recorder::isRecording() const {
    return !!recFile;
}

const char* Recorder::getCurrentFilename() const {
    return recFilename;
}

bool Recorder::openPlayback(const char* filename) {
    if (pbFile) pbFile.close();
    if (!filename || filename[0] == '\0') return false;

    char path[72];
    if (filename[0] == '/') {
        strncpy(path, filename, sizeof(path) - 1);
        path[sizeof(path) - 1] = '\0';
    } else {
        snprintf(path, sizeof(path), "/%s", filename);
    }

    pbFile = SD.open(path, FILE_READ);
    if (!pbFile) return false;

    if (!readPlaybackHeader(pbFile)) {
        pbFile.close();
        return false;
    }
    pbSamplesRead = 0;
    return true;
}

bool Recorder::readNextSample(Sample& s) {
    if (!pbFile) return false;
    if (pbSamplesRead >= pbHeader.sampleCount) return false;

    if (pbVersion == VERSION_V2) {
        if (pbFile.read(reinterpret_cast<uint8_t*>(&s), sizeof(Sample)) != sizeof(Sample)) {
            return false;
        }
    } else {
        SampleV1 s1{};
        if (pbFile.read(reinterpret_cast<uint8_t*>(&s1), sizeof(SampleV1)) != sizeof(SampleV1)) {
            return false;
        }
        s.dt = (pbHeader.sampleRate > 0) ? (1.0f / (float)pbHeader.sampleRate) : 0.02f;
        s.ax = s1.ax; s.ay = s1.ay; s.az = s1.az;
        s.gx = s1.gx; s.gy = s1.gy; s.gz = s1.gz;
        s.q0 = s1.q0; s.q1 = s1.q1; s.q2 = s1.q2; s.q3 = s1.q3;
        s.px = s1.px; s.py = s1.py; s.pz = s1.pz;
    }

    pbSamplesRead++;
    return true;
}

void Recorder::closePlayback() {
    if (pbFile) pbFile.close();
}

bool Recorder::seekPlaybackToStart() {
    if (!pbFile) return false;
    if (!pbFile.seek(pbDataOffset)) return false;
    pbSamplesRead = 0;
    return true;
}

uint32_t Recorder::getPlaybackTotal() const {
    return pbHeader.sampleCount;
}

const Recorder::HeaderV2& Recorder::getPlaybackHeader() const {
    return pbHeader;
}

int Recorder::getFileList(const char* ext, char list[MAX_FILES][64]) {
    int count = 0;
    File root = SD.open("/");
    if (!root) return 0;

    int extLen = (int)strlen(ext);
    while (true) {
        File entry = root.openNextFile();
        if (!entry) break;
        if (!entry.isDirectory()) {
            const char* name = entry.name();
            // Strip leading '/' for clean display
            if (name[0] == '/') name++;
            int len = (int)strlen(name);
            if (len >= extLen && strcasecmp(name + len - extLen, ext) == 0) {
                strncpy(list[count], name, 63);
                list[count][63] = '\0';
                count++;
                if (count >= MAX_FILES) {
                    entry.close();
                    break;
                }
            }
        }
        entry.close();
    }
    root.close();

    // Sort descending so newest TRAJ_xxx.BIN appears at the top
    for (int i = 0; i < count - 1; i++) {
        for (int j = i + 1; j < count; j++) {
            if (strcmp(list[i], list[j]) < 0) {
                char tmp[64];
                memcpy(tmp, list[i], 64);
                memcpy(list[i], list[j], 64);
                memcpy(list[j], tmp, 64);
            }
        }
    }
    return count;
}
