#pragma once

#include <cstdint>
#include <FS.h>
#include <SD.h>

class Recorder {
public:
    static constexpr int MAX_FILES = 32;

    struct Sample {
        float ax, ay, az;
        float gx, gy, gz;
        float q0, q1, q2, q3;
        float px, py, pz;
    };

    Recorder();
    bool begin(int csPin = SS);
    void end();

    bool startRecording();
    bool writeSample(const Sample& s);
    void stopRecording();
    bool isRecording() const;

    bool openPlayback(const char* filename);
    bool readNextSample(Sample& s);
    void closePlayback();
    bool seekPlaybackToStart();
    uint32_t getPlaybackTotal() const;

    int getFileList(const char* ext, char list[MAX_FILES][64]);

private:
    struct Header {
        uint32_t magic;
        uint8_t version;
        uint32_t sampleRate;
        uint32_t sampleCount;
        uint32_t reserved;
    };

    bool writeHeader(File& f, uint32_t count);
    bool readHeader(File& f, Header& h);

    File recFile;
    File pbFile;
    Header pbHeader;
    uint32_t pbSamplesRead = 0;

    static constexpr uint32_t MAGIC = 0x54494D55;
    static constexpr uint8_t VERSION = 0x01;
    static constexpr uint32_t HEADER_SIZE = 16;
    static constexpr uint32_t SAMPLE_SIZE = 40;
};
