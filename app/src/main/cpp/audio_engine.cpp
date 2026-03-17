#include "audio_engine.h"
#include <cmath>
#include <fstream>
#include <algorithm>
#include <time.h>

// 辅助函数：获取当前系统启动时间 (纳秒)，与 SensorEvent.timestamp 对齐
static int64_t getBootTimeNs() {
    struct timespec ts;
    clock_gettime(CLOCK_BOOTTIME, &ts);
    return (int64_t)ts.tv_sec * 1000000000LL + ts.tv_nsec;
}

AudioEngine::AudioEngine() {
    mAlgo.init(48000);

    mMaxFrames = 48000 * 10; // 最多录10秒
    // 【修复】单通道(Mono)，不需要 *2
    mRecordedData.resize(mMaxFrames);
    mSensorQueue.reserve(2000);
    mProcessingBuffer.reserve(48000);
}

AudioEngine::~AudioEngine() {
    stop();
}

bool AudioEngine::startRecording() {
    {
        std::lock_guard<std::mutex> lock(mSensorLock);
        mSensorQueue.clear();
    }
    mAlgo.reset();
    mCurrentFrameIndex = 0;
    mTotalSamplesProcessed = 0;
    mStreamStartTimeNs = 0;
    mProcessingBuffer.clear();

    oboe::AudioStreamBuilder builder;
    builder.setDirection(oboe::Direction::Input);
    builder.setPerformanceMode(oboe::PerformanceMode::LowLatency);
    builder.setSharingMode(oboe::SharingMode::Exclusive);
    builder.setFormat(oboe::AudioFormat::Float);
    builder.setChannelCount(oboe::ChannelCount::Mono);
    builder.setSampleRate(48000);
    builder.setCallback(this);

    oboe::Result result = builder.openStream(mStream);
    if (result != oboe::Result::OK) {
        LOGE("Failed to open stream. Error: %s", oboe::convertToText(result));
        return false;
    }

    // === Deep Flush (深度清空缓冲区) ===
    if (mStream) {
        int32_t numFramesToFlush = mStream->getSampleRate() / 10; // 100ms
        if (numFramesToFlush > 0) {
            std::vector<float> dummy(numFramesToFlush);
            int32_t totalFlushed = 0;
            int maxRetry = 10;
            int32_t readCount = 0;

            do {
                auto readResult = mStream->read(dummy.data(), numFramesToFlush, 0);
                if (readResult) {
                    readCount = readResult.value();
                    totalFlushed += readCount;
                } else {
                    readCount = 0;
                }
                maxRetry--;
            } while (readCount > 0 && maxRetry > 0);

            LOGD("Deep Flushed total %d frames from stream.", totalFlushed);
        }
    }

    // 记录音频流启动时刻 (BOOTTIME)
    mStreamStartTimeNs = getBootTimeNs();

    result = mStream->requestStart();
    if (result != oboe::Result::OK) {
        LOGE("Failed to start stream. Error: %s", oboe::convertToText(result));
        mStream->close();
        return false;
    }

    isRecording = true;
    return true;
}

void AudioEngine::stop() {
    if (!isRecording) return;
    isRecording = false;

    if (mStream) {
        mStream->stop();
        mStream->close();
        mStream.reset();
    }
}

// ============================================================
// 【关键修复】传感器插值：线性插值获取精确的 yaw 角度
// ============================================================
float AudioEngine::findYawForTime(int64_t timestampNs) {
    // 必须在已持有 mSensorLock 的情况下调用，或者传入拷贝
    // 这里我们假设调用方已经持有锁

    if (mSensorQueue.empty()) return 0.0f;

    // 如果时间戳在第一个传感器数据之前
    if (timestampNs <= mSensorQueue.front().timestamp) {
        return mSensorQueue.front().yawRad;
    }

    // 如果时间戳在最后一个传感器数据之后
    if (timestampNs >= mSensorQueue.back().timestamp) {
        return mSensorQueue.back().yawRad;
    }

    // 二分搜索找到最近的两个传感器数据点
    int lo = 0, hi = (int)mSensorQueue.size() - 1;
    while (lo + 1 < hi) {
        int mid = (lo + hi) / 2;
        if (mSensorQueue[mid].timestamp <= timestampNs) {
            lo = mid;
        } else {
            hi = mid;
        }
    }

    // 线性插值
    const auto& s0 = mSensorQueue[lo];
    const auto& s1 = mSensorQueue[hi];

    int64_t dt = s1.timestamp - s0.timestamp;
    if (dt <= 0) return s0.yawRad;

    float alpha = (float)(timestampNs - s0.timestamp) / (float)dt;
    alpha = std::max(0.0f, std::min(1.0f, alpha));

    // 处理角度环绕 (-PI 到 PI)
    float diff = s1.yawRad - s0.yawRad;
    if (diff > (float)M_PI) diff -= 2.0f * (float)M_PI;
    if (diff < -(float)M_PI) diff += 2.0f * (float)M_PI;

    return s0.yawRad + alpha * diff;
}

AlgoDiagnostics AudioEngine::getAlgoDiagnostics() {
    return mAlgo.getDiagnostics();
}

oboe::DataCallbackResult AudioEngine::onAudioReady(
        oboe::AudioStream *audioStream,
        void *audioData,
        int32_t numFrames) {

    if (!isRecording) return oboe::DataCallbackResult::Stop;

    float* floatData = static_cast<float*>(audioData);

    // 1. 保存原始录音数据
    if (mCurrentFrameIndex + numFrames < mMaxFrames) {
        std::copy(floatData, floatData + numFrames,
                  mRecordedData.begin() + mCurrentFrameIndex);
        mCurrentFrameIndex += numFrames;
    }

    // 2. 累积数据到处理缓冲区
    mProcessingBuffer.insert(mProcessingBuffer.end(), floatData, floatData + numFrames);

    int chirpSize = 2400;
    int searchWindow = 1200;
    int processSize = chirpSize + searchWindow; // 3600

    while ((int)mProcessingBuffer.size() >= processSize) {

        int64_t frameCenterSample = mTotalSamplesProcessed + chirpSize / 2;
        int64_t frameCenterTimeNs = mStreamStartTimeNs +
                (int64_t)((double)frameCenterSample / 48000.0 * 1e9);

        float currentYaw = 0.0f;
        {
            std::lock_guard<std::mutex> lock(mSensorLock);
            currentYaw = findYawForTime(frameCenterTimeNs);
        }

        mAlgo.pushRawFrame(mProcessingBuffer.data(), processSize,
                           mTotalSamplesProcessed, frameCenterTimeNs, currentYaw);

        // 【新增】每隔 LIVE_DIAG_INTERVAL 个窗口做一次实时诊断
        mLiveDiagCounter++;
        if (mLiveDiagCounter >= LIVE_DIAG_INTERVAL) {
            mLiveDiagCounter = 0;
            mAlgo.updateLiveDiagnostics(mProcessingBuffer.data(), processSize, currentYaw);
        }

        mProcessingBuffer.erase(mProcessingBuffer.begin(),
                                mProcessingBuffer.begin() + chirpSize);
        mTotalSamplesProcessed += chirpSize;
    }

    // --- RMS 诊断 ---
    if (numFrames > 0) {
        double sumSq = 0.0;
        for (int i = 0; i < numFrames; ++i) {
            float val = floatData[i];
            sumSq += val * val;
        }
        std::lock_guard<std::mutex> lock(mDiagLock);
        float rms = sqrt(sumSq / numFrames);
        mCurrentDiag.rmsDB = (rms > 1e-9) ? 20.0f * log10(rms) : -100.0f;
        mCurrentDiag.isSilent = (rms < 1e-9);
        mCurrentDiag.targetSignalDB = mCurrentDiag.rmsDB;
        mCurrentDiag.sampleRate = 48000;
    }

    return oboe::DataCallbackResult::Continue;
}

bool AudioEngine::saveToFile(const std::string& filePath) {
    if (mRecordedData.empty() || mCurrentFrameIndex == 0) return false;
    std::ofstream outFile(filePath, std::ios::binary);
    if (!outFile) return false;
    // 【修复】Mono: 只写实际录制的帧数
    size_t dataSize = mCurrentFrameIndex * sizeof(float);
    outFile.write(reinterpret_cast<const char*>(mRecordedData.data()), dataSize);
    return true;
}

bool AudioEngine::saveSensorLog(const std::string& filePath) {
    std::lock_guard<std::mutex> lock(mSensorLock);
    if (mSensorQueue.empty()) return false;

    std::ofstream outFile(filePath);
    if (!outFile) return false;

    outFile << "timestamp,yaw_rad\n";
    for (const auto& sensor : mSensorQueue) {
        outFile << sensor.timestamp << "," << sensor.yawRad << "\n";
    }
    return true;
}

void AudioEngine::pushSensorData(int64_t timestamp, float yaw) {
    std::lock_guard<std::mutex> lock(mSensorLock);
    mSensorQueue.push_back({timestamp, yaw});
}

float AudioEngine::getCalculatedAngle() {
    return mAlgo.computeDirection();
}

MicDiagnostics AudioEngine::getDiagnostics() {
    std::lock_guard<std::mutex> lock(mDiagLock);
    return mCurrentDiag;
}

void AudioEngine::onErrorAfterClose(oboe::AudioStream *stream, oboe::Result result) {
    if (result == oboe::Result::ErrorDisconnected) {
        LOGE("Audio stream disconnected!");
    }
}
