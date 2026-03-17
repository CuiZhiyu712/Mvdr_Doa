#ifndef ACOUSTIC_SONAR_AUDIO_ENGINE_H
#define ACOUSTIC_SONAR_AUDIO_ENGINE_H

#include <oboe/Oboe.h>
#include <android/log.h>
#include <vector>
#include <string>
#include <mutex>
#include <atomic>
#include "acoustic_algo.h"

// Log Macros
#define TAG "AcousticEngine"
#define LOGD(...) __android_log_print(ANDROID_LOG_DEBUG, TAG, __VA_ARGS__)
#define LOGE(...) __android_log_print(ANDROID_LOG_ERROR, TAG, __VA_ARGS__)

struct SensorData {
    int64_t timestamp;  // BOOTTIME 纳秒
    float yawRad;
};

// 诊断数据结构
struct MicDiagnostics {
    float rmsDB;
    float targetSignalDB;
    bool isSilent;
    int32_t sampleRate;
};

class AudioEngine : public oboe::AudioStreamCallback {
public:
    AudioEngine();
    ~AudioEngine();

    bool startRecording();
    void stop();

    MicDiagnostics getDiagnostics();
    AlgoDiagnostics getAlgoDiagnostics();   // 新增：获取算法诊断数据
    float getCalculatedAngle();
    void pushSensorData(int64_t timestamp, float yaw);
    bool saveToFile(const std::string& filePath);
    bool saveSensorLog(const std::string& filePath);

    oboe::DataCallbackResult onAudioReady(
            oboe::AudioStream *audioStream,
            void *audioData,
            int32_t numFrames) override;

    void onErrorAfterClose(oboe::AudioStream *stream, oboe::Result result) override;

private:
    std::shared_ptr<oboe::AudioStream> mStream;
    std::atomic<bool> isRecording {false};
    AcousticAlgo mAlgo;

    std::vector<float> mRecordedData;
    int32_t mCurrentFrameIndex = 0;
    int32_t mMaxFrames = 0;

    std::vector<SensorData> mSensorQueue;
    std::mutex mSensorLock;

    /**
     * 通过线性插值，从传感器队列中找到给定时间戳对应的 yaw 角度
     */
    float findYawForTime(int64_t timestampNs);

    std::mutex mDiagLock;
    MicDiagnostics mCurrentDiag = {-100.0f, -100.0f, true, 0};

    // --- 滑动处理缓冲 ---
    std::vector<float> mProcessingBuffer;

    // --- 音频时间戳跟踪 ---
    int64_t mStreamStartTimeNs = 0;         // 音频流启动时的 BOOTTIME
    int64_t mTotalSamplesProcessed = 0;      // 累计处理的采样数

    // 实时诊断节流：每N帧更新一次
    int mLiveDiagCounter = 0;
    static constexpr int LIVE_DIAG_INTERVAL = 5; // 每5个处理窗口更新一次
};

#endif //ACOUSTIC_SONAR_AUDIO_ENGINE_H