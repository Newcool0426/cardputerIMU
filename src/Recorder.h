#pragma once

#include <cstdint>
#include <SD.h>

class Recorder {
public:
    struct Sample {
        uint32_t timestamp;
        float ax, ay, az;
        float gx, gy, gz;
        float px, py, pz;
    };

    struct FileEntry {
        char name[32];
        uint32_t size;
    };

    bool begin(int csPin);
    bool isReady() const;

    bool startRecording();
    bool addSample(uint32_t t_ms, float ax, float ay, float az,
                   float gx, float gy, float gz,
                   float px, float py, float pz);
    void stopRecording();
    bool isRecording() const;
    uint32_t getRecordedCount() const;

    int listFiles(FileEntry* files, int maxFiles);
    bool openPlayback(const char* filename);
    bool readNextSample(Sample& s);
    void closePlayback();
    uint32_t getPlaybackCount() const;
    uint32_t getPlaybackTotal() const;

private:
    static constexpr uint32_t MAGIC = 0x544D5549;
    static constexpr uint16_t VERSION = 1;
    static constexpr uint16_t SAMPLE_RATE = 50;

    File recFile;
    File pbFile;
    uint32_t sampleCount = 0;
    uint32_t pbTotalSamples = 0;
    uint32_t pbReadSamples = 0;
    int nextFileIndex = 1;
    bool sdReady = false;
    bool recording = false;

    struct Header {
        uint32_t magic;
        uint16_t version;
        uint16_t sampleRate;
        uint32_t sampleCount;
        uint32_t reserved;
    };

    void findNextIndex();
};
