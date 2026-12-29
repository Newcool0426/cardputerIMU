#pragma once

#include <cstdint>
#include <FS.h>
#include <SD.h>

class Recorder {
public:
    static constexpr int MAX_FILES = 32;
    static constexpr uint32_t MAGIC = 0x54494D55; // "TIMU"
    static constexpr uint8_t VERSION_V1 = 0x01;
    static constexpr uint8_t VERSION_V2 = 0x02;

    struct __attribute__((packed)) HeaderV2 {
        uint32_t magic;
        uint8_t  version;
        uint8_t  mode;        // 0 = PDR, 1 = INS
        uint16_t sampleRate;  // nominal Hz (e.g. 100)
        uint32_t sampleCount;
        float    gRef;        // calibrated gravity norm (in g)
        float    gyroBiasX;   // deg/s
        float    gyroBiasY;
        float    gyroBiasZ;
    };
    static_assert(sizeof(HeaderV2) == 28, "HeaderV2 must be 28 bytes");

    struct __attribute__((packed)) Sample {
        float dt;             // actual sample interval (s)
        float ax, ay, az;     // raw accel (g)
        float gx, gy, gz;     // raw gyro (deg/s)
        float q0, q1, q2, q3; // orientation quaternion
        float px, py, pz;     // real-time estimated position (m)
    };
    static_assert(sizeof(Sample) == 56, "Sample must be 56 bytes");

    // Legacy V1 layout (for reading old recordings safely)
    struct HeaderV1 {
        uint32_t magic;
        uint8_t  version;
        uint32_t sampleRate;
        uint32_t sampleCount;
        uint32_t reserved;
    };
    struct SampleV1 {
        float ax, ay, az;
        float gx, gy, gz;
        float q0, q1, q2, q3;
        float px, py, pz;
    };

    Recorder();
    bool begin(int csPin = -1);
    void end();

    bool startRecording(uint8_t mode, uint16_t sampleRate, float gRef,
                        float gxBias, float gyBias, float gzBias);
    bool writeSample(const Sample& s);
    bool flushBuffer();
    void stopRecording();
    bool isRecording() const;
    const char* getCurrentFilename() const;

    bool openPlayback(const char* filename);
    bool readNextSample(Sample& s);
    void closePlayback();
    bool seekPlaybackToStart();
    uint32_t getPlaybackTotal() const;
    const HeaderV2& getPlaybackHeader() const;

    int getFileList(const char* ext, char list[MAX_FILES][64]);

private:
    static constexpr int WRITE_BUF_SAMPLES = 64;

    bool writeHeaderV2(File& f, const HeaderV2& h);
    bool readPlaybackHeader(File& f);

    File recFile;
    HeaderV2 recHeader{};
    uint32_t recWrittenSamples = 0;
    char recFilename[64] = {};

    Sample writeBuf[WRITE_BUF_SAMPLES];
    int writeBufCount = 0;

    File pbFile;
    HeaderV2 pbHeader{};
    uint8_t pbVersion = VERSION_V2;
    uint32_t pbDataOffset = sizeof(HeaderV2);
    uint32_t pbSamplesRead = 0;
};
