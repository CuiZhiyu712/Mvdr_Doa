#include <jni.h>
#include <string>
#include <memory>
#include "audio_engine.h"

// 使用 unique_ptr 管理 AudioEngine 的全局单例
// 这样可以确保在该文件多次被调用时，引擎的状态（录音、缓冲区）保持一致
static std::unique_ptr<AudioEngine> engine;

extern "C" JNIEXPORT jboolean JNICALL
Java_com_example_mvdr_1doa_MainActivity_initAudio(JNIEnv* env, jobject /* this */) {
    if (!engine) {
        engine = std::make_unique<AudioEngine>();
    }
    return JNI_TRUE;
}

extern "C" JNIEXPORT jboolean JNICALL
Java_com_example_mvdr_1doa_MainActivity_startRecording(JNIEnv* env, jobject /* this */) {
    if (engine) {
        return engine->startRecording();
    }
    return JNI_FALSE;
}

extern "C" JNIEXPORT void JNICALL
Java_com_example_mvdr_1doa_MainActivity_stopRecording(JNIEnv* env, jobject /* this */) {
    if (engine) {
        engine->stop();
    }
}

extern "C" JNIEXPORT jboolean JNICALL
Java_com_example_mvdr_1doa_MainActivity_saveWaveFile(JNIEnv* env, jobject /* this */, jstring path) {
    if (!engine) return JNI_FALSE;

    const char *nativePath = env->GetStringUTFChars(path, 0);
    bool result = engine->saveToFile(std::string(nativePath));
    env->ReleaseStringUTFChars(path, nativePath);

    return result;
}

extern "C" JNIEXPORT jboolean JNICALL
Java_com_example_mvdr_1doa_MainActivity_saveSensorFile(JNIEnv* env, jobject /* this */, jstring path) {
    if (!engine) return JNI_FALSE;

    const char *nativePath = env->GetStringUTFChars(path, 0);
    bool result = engine->saveSensorLog(std::string(nativePath));
    env->ReleaseStringUTFChars(path, nativePath);

    return result;
}

extern "C" JNIEXPORT void JNICALL
Java_com_example_mvdr_1doa_MainActivity_sendSensorData(JNIEnv* env, jobject /* this */, jlong timestamp, jfloat yawRad) {
    if (engine) {
        // 将 Kotlin 传来的传感器数据塞入 C++ 引擎队列
        engine->pushSensorData(timestamp, yawRad);
    }
}

extern "C" JNIEXPORT jfloat JNICALL
Java_com_example_mvdr_1doa_MainActivity_getCalculatedResult(JNIEnv* env, jobject /* this */) {
    if (engine) {
        return engine->getCalculatedAngle();
    }
    return 0.0f;
}

// ============================================================
// 新增：获取算法诊断数据
// 返回一个 float 数组，布局如下：
//  [0]   spatialSpectrum 长度 (361)
//  [1..361] spatialSpectrum 数据
//  [362] spectrumPeakAngle
//  [363] spectrumPeakDB
//  [364] sidelobeDB
//  [365] sidelobeRatio (PSLR)
//  [366] beamwidth3dB
//  [367] rangeProfile 长度 (最多200)
//  [368..567] rangeProfile 数据
//  [568] directPathIdx
//  [569] directPathAmp
//  [570] multipathRatio
//  [571] peakIndexHistory 长度
//  [572..?] peakIndexHistory 数据
//  [後] clockDriftPPM, clockDriftSlope, totalFrames, validFrames,
//       yawSpanDeg, snrEstimateDB, hasResult(0/1)
// ============================================================
extern "C" JNIEXPORT jfloatArray JNICALL
Java_com_example_mvdr_1doa_MainActivity_getAlgoDiagnostics(JNIEnv* env, jobject /* this */) {
    if (!engine) return nullptr;

    AlgoDiagnostics d = engine->getAlgoDiagnostics();

    // 预分配足够大的 vector
    std::vector<float> out;
    out.reserve(800);

    // 空间谱
    out.push_back((float)d.spatialSpectrum.size());
    for (float v : d.spatialSpectrum) out.push_back(v);
    out.push_back(d.spectrumPeakAngle);
    out.push_back(d.spectrumPeakDB);
    out.push_back(d.sidelobeDB);
    out.push_back(d.sidelobeRatio);
    out.push_back(d.beamwidth3dB);

    // Range Profile
    out.push_back((float)d.rangeProfile.size());
    for (float v : d.rangeProfile) out.push_back(v);
    out.push_back((float)d.directPathIdx);
    out.push_back(d.directPathAmp);
    out.push_back(d.multipathRatio);

    // 峰值历史
    out.push_back((float)d.peakIndexHistory.size());
    for (float v : d.peakIndexHistory) out.push_back(v);

    // 综合统计
    out.push_back(d.clockDriftPPM);
    out.push_back(d.clockDriftSlope);
    out.push_back((float)d.totalFrames);
    out.push_back((float)d.validFrames);
    out.push_back(d.yawSpanDeg);
    out.push_back(d.snrEstimateDB);
    out.push_back(d.hasResult ? 1.0f : 0.0f);

    // 麦克风 RMS 电平 (dB) — 从 AudioEngine 实时诊断中读取
    MicDiagnostics mic = engine->getDiagnostics();
    out.push_back(mic.rmsDB);

    jfloatArray result = env->NewFloatArray((jsize)out.size());
    if (result) {
        env->SetFloatArrayRegion(result, 0, (jsize)out.size(), out.data());
    }
    return result;
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_example_mvdr_1doa_MainActivity_stringFromJNI(
        JNIEnv* env,
        jobject /* this */) {
    std::string hello = "Hello from C++ Audio Engine";
    return env->NewStringUTF(hello.c_str());
}