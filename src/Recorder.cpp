#include "Recorder.h"
#include <SPI.h>
#include <M5Cardputer.h>

Recorder::Recorder() {}

bool Recorder::begin(int csPin) {
    SPI.begin(M5.getPin(m5::sd_spi_sclk),
              M5.getPin(m5::sd_spi_miso),
              M5.getPin(m5::sd_spi_mosi),
              csPin);
    if (!SD.begin(csPin, SPI, 25000000)) return false;
    return true;
}

void Recorder::end() {
    if (recFile) recFile.close();
    if (pbFile) pbFile.close();
}

bool Recorder::writeHeader(File& f, uint32_t count) {
    if (!f) return false;
    f.seek(0);
    Header h;
    h.magic = MAGIC;
    h.version = VERSION;
    h.sampleRate = 50;
    h.sampleCount = count;
    h.reserved = 0;
    return f.write((uint8_t*)&h, sizeof(h)) == sizeof(h);
}

bool Recorder::readHeader(File& f, Header& h) {
    if (!f) return false;
    f.seek(0);
    return f.read((uint8_t*)&h, sizeof(h)) == sizeof(h) && h.magic == MAGIC;
}

bool Recorder::startRecording() {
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

    Header h;
    h.magic = MAGIC;
    h.version = VERSION;
    h.sampleRate = 50;
    h.sampleCount = 0;
    h.reserved = 0;
    recFile.write((uint8_t*)&h, sizeof(h));
    return true;
}

bool Recorder::writeSample(const Sample& s) {
    if (!recFile) return false;
    return recFile.write((uint8_t*)&s, sizeof(s)) == sizeof(s);
}

void Recorder::stopRecording() {
    if (!recFile) return;
    uint32_t sz = recFile.size();
    uint32_t count = (sz - HEADER_SIZE) / SAMPLE_SIZE;
    writeHeader(recFile, count);
    recFile.close();
}

bool Recorder::isRecording() const { return !!recFile; }

bool Recorder::openPlayback(const char* filename) {
    if (pbFile) pbFile.close();
    pbFile = SD.open(filename, FILE_READ);
    if (!pbFile) return false;
    if (!readHeader(pbFile, pbHeader)) {
        pbFile.close();
        return false;
    }
    pbSamplesRead = 0;
    return true;
}

bool Recorder::readNextSample(Sample& s) {
    if (!pbFile) return false;
    if (pbSamplesRead >= pbHeader.sampleCount) return false;
    if (pbFile.read((uint8_t*)&s, sizeof(s)) != sizeof(s)) return false;
    pbSamplesRead++;
    return true;
}

void Recorder::closePlayback() {
    if (pbFile) pbFile.close();
}

bool Recorder::seekPlaybackToStart() {
    if (!pbFile) return false;
    pbFile.seek(HEADER_SIZE);
    pbSamplesRead = 0;
    return true;
}

uint32_t Recorder::getPlaybackTotal() const {
    return pbHeader.sampleCount;
}

int Recorder::getFileList(const char* ext, char list[MAX_FILES][64]) {
    int count = 0;
    File root = SD.open("/");
    if (!root) return 0;
    while (true) {
        File entry = root.openNextFile();
        if (!entry) break;
        if (!entry.isDirectory()) {
            const char* name = entry.name();
            int len = strlen(name);
            if (len >= 4 && strcasecmp(name + len - 4, ext) == 0) {
                strncpy(list[count], name, 63);
                list[count][63] = '\0';
                count++;
                if (count >= MAX_FILES) break;
            }
        }
        entry.close();
    }
    root.close();
    return count;
}
