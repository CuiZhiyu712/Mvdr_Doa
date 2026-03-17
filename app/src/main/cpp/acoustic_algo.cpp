#include "acoustic_algo.h"
#include <cmath>
#include <android/log.h>
#include <vector>
#include <complex>
#include <iostream>
#include <fstream>
#include <algorithm>
#include <numeric>

#define TAG "AcousticAlgo"
#define LOGI(...) __android_log_print(ANDROID_LOG_INFO, TAG, __VA_ARGS__)
#define LOGW(...) __android_log_print(ANDROID_LOG_WARN, TAG, __VA_ARGS__)
#define LOGE(...) __android_log_print(ANDROID_LOG_ERROR, TAG, __VA_ARGS__)

using namespace Eigen;
using namespace std;

const float PI = 3.14159265358979323846f;
const float SOUND_SPEED = 343.0f;

// ============================================================
// 构造 / 析构
// ============================================================
AcousticAlgo::AcousticAlgo() {
    mRawFrames.reserve(4000);
}

AcousticAlgo::~AcousticAlgo() {}

// ============================================================
// 初始化
// ============================================================
void AcousticAlgo::init(int sampleRate) {
    mSampleRate = sampleRate;
    mRadius = 0.50f; // 手臂长度 ~50cm
    generateReferenceChirp();
    mCachedFftSize = 0;
    mLastPeakIdx = -1;
    mLastPeakSmoothedIdx = -1.0f;
}

void AcousticAlgo::reset() {
    mRawFrames.clear();
    mLastPeakIdx = -1;
    mLastPeakSmoothedIdx = -1.0f;
    mLivePeakHistory.clear();
    mLiveYawHistory.clear();
}

// ============================================================
// 推送原始帧 (含时间戳)
// ============================================================
void AcousticAlgo::pushRawFrame(const float* audioData, int numFrames,
                                 int64_t globalIndex, int64_t timestampNs, float yawRad) {
    RawFrame frame;
    frame.audioData.assign(audioData, audioData + numFrames);
    frame.globalIndex = globalIndex;
    frame.timestampNs = timestampNs;
    frame.yawRad = yawRad;
    mRawFrames.push_back(frame);
}

// ============================================================
// 生成参考 Chirp 信号 (解析信号 + Hamming 窗)
// ============================================================
void AcousticAlgo::generateReferenceChirp() {
    int N = (int)(mSampleRate * PULSE_DURATION);
    mRefChirp.resize(N);
    mHammingWindow.resize(N);

    for (int i = 0; i < N; ++i) {
        float t = (float)i / mSampleRate;
        float k = (F_END - F_START) / PULSE_DURATION;
        float phase = 2.0f * PI * (F_START * t + 0.5f * k * t * t);

        // Hamming 窗: 提高旁瓣抑制，减少多径干扰
        float w = 0.54f - 0.46f * cosf(2.0f * PI * i / (N - 1));
        mHammingWindow[i] = w;

        mRefChirp[i] = std::polar(w, phase); // 加窗的解析信号
    }
}

// ============================================================
// FFT 快速脉冲压缩
// ============================================================
std::vector<std::complex<float>> AcousticAlgo::performPulseCompressionFFT(
        const std::vector<float>& signal) {
    size_t N = signal.size();
    size_t M = mRefChirp.size();

    if (N < M) return {};

    size_t minSize = N + M - 1;
    size_t fftSize = 1;
    while (fftSize < minSize) fftSize *= 2;

    // 缓存参考信号频域共轭 (只在 fftSize 变化时重算)
    if (fftSize != mCachedFftSize) {
        std::vector<std::complex<float>> paddedRef(fftSize, 0.0f);
        for (size_t i = 0; i < M; ++i) {
            paddedRef[i] = mRefChirp[i];
        }

        mRefChirpFreq.resize(fftSize);
        mFft.fwd(mRefChirpFreq, paddedRef);

        for (size_t i = 0; i < fftSize; ++i) {
            mRefChirpFreq[i] = std::conj(mRefChirpFreq[i]);
        }
        mCachedFftSize = fftSize;
    }

    // 对输入信号也加 Hamming 窗 (只对前 M 个样本加窗以匹配 chirp 长度)
    std::vector<float> paddedSignal(fftSize, 0.0f);
    std::copy(signal.begin(), signal.end(), paddedSignal.begin());

    std::vector<std::complex<float>> signalFreq(fftSize);
    mFft.fwd(signalFreq, paddedSignal);

    // 频域相乘
    for (size_t i = 0; i < fftSize; ++i) {
        signalFreq[i] *= mRefChirpFreq[i];
    }

    // IFFT
    std::vector<std::complex<float>> resultFull(fftSize);
    mFft.inv(resultFull, signalFreq);

    // 归一化: Eigen FFT 的 inv 已经做了 1/N 归一化
    size_t validOutputSize = N - M + 1;
    if (validOutputSize > N) validOutputSize = N; // 安全
    std::vector<std::complex<float>> result(validOutputSize);
    for (size_t i = 0; i < validOutputSize; ++i) {
        result[i] = resultFull[i];
    }

    return result;
}

// ============================================================
// 抛物线插值: 在离散峰值周围做二次拟合获得亚采样精度
// ============================================================
float AcousticAlgo::parabolaInterp(const std::vector<std::complex<float>>& correlated, int peakIdx) {
    int n = (int)correlated.size();
    if (peakIdx <= 0 || peakIdx >= n - 1) return (float)peakIdx;

    float a0 = std::abs(correlated[peakIdx - 1]);
    float a1 = std::abs(correlated[peakIdx]);
    float a2 = std::abs(correlated[peakIdx + 1]);

    // 二次插值偏移量: delta = 0.5*(a0-a2) / (a0 - 2*a1 + a2)
    float denom = a0 - 2.0f * a1 + a2;
    if (std::abs(denom) < 1e-12f) return (float)peakIdx;

    float delta = 0.5f * (a0 - a2) / denom;
    delta = std::max(-0.5f, std::min(0.5f, delta)); // 限制在 [-0.5, 0.5]

    return (float)peakIdx + delta;
}

// ============================================================
// 寻找直达波索引 (带跟踪和平滑)
// ============================================================
int AcousticAlgo::findDirectPathIndex(const std::vector<std::complex<float>>& correlated,
                                       int frameIdx, int warmupFrames) {
    int n = (int)correlated.size();
    if (n == 0) return 0;

    // 1. 搜索范围：直达波应在前半部分
    int searchLimit = std::min(n, (int)(mSampleRate * 0.025f)); // 最远 ~8.5m
    if (searchLimit < 10) searchLimit = n;

    // 2. 找全局最大峰值
    float maxAmp = 0.0f;
    int maxIdx = 0;
    for (int i = 5; i < searchLimit; ++i) { // 跳过前5个样本(DC 泄漏)
        float mag = std::abs(correlated[i]);
        if (mag > maxAmp) {
            maxAmp = mag;
            maxIdx = i;
        }
    }

    if (maxAmp < 1e-10f) return maxIdx; // 纯噪声

    // 3. 从最大峰值向前回溯，寻找"第一个显著上升沿"（直达波通常最早到达）
    float threshold = maxAmp * 0.20f; // 20% 阈值
    int firstPeakIdx = maxIdx;

    for (int i = maxIdx - 1; i > 5; --i) {
        float curr = std::abs(correlated[i]);
        if (curr < threshold) {
            // 找到低于阈值的位置，前面一个就是"直达波起始"
            firstPeakIdx = i + 1;
            break;
        }
        // 如果找到局部峰且超过阈值，更新为更早的直达波候选
        if (i > 5 && i < n - 1) {
            float prev = std::abs(correlated[i - 1]);
            float next = std::abs(correlated[i + 1]);
            if (curr > prev && curr > next && curr > threshold) {
                firstPeakIdx = i;
            }
        }
    }

    int peakIdx = firstPeakIdx;

    // 4. 峰值跟踪逻辑 (热身阶段之后)
    if (frameIdx > warmupFrames && mLastPeakIdx >= 0) {
        int maxDrift = (int)(mSampleRate * 0.001f); // 允许最大1ms漂移 (~48样本)
        if (maxDrift < 20) maxDrift = 20;

        if (std::abs(peakIdx - mLastPeakIdx) > maxDrift) {
            // 检查新峰值是否显著更强
            float ampAtNew = std::abs(correlated[peakIdx]);
            float ampAtOld = (mLastPeakIdx < n) ? std::abs(correlated[mLastPeakIdx]) : 0.0f;

            if (ampAtNew > 3.0f * ampAtOld) {
                // 新峰值显著更强，允许跳变（可能是真正的信号变化）
            } else {
                // 在上一帧峰值附近局部搜索
                int searchStart = std::max(5, mLastPeakIdx - maxDrift);
                int searchEnd = std::min(searchLimit, mLastPeakIdx + maxDrift);

                float localMax = 0;
                int localIdx = mLastPeakIdx;

                for (int k = searchStart; k < searchEnd; ++k) {
                    float mag = std::abs(correlated[k]);
                    if (mag > localMax) {
                        localMax = mag;
                        localIdx = k;
                    }
                }
                peakIdx = localIdx;
            }
        }
    }

    mLastPeakIdx = peakIdx;
    return peakIdx;
}

// ============================================================
// 【修复 #3】时钟频偏估计 - IQR鲁棒差分法
//
// 核心难点: peak index 变化 = 运动距离变化 + CFO漂移
//   运动分量: 每帧可达数个采样点（用户画弧）
//   CFO分量:  仅 ~0.01-0.05 samples/frame (对应 5-20 ppm)
//   两者量级差100倍以上，且yaw与time高度共线性，线性回归无法分离
//
// 鲁棒方案:
//   1. 对相邻帧计算 Δpeak 和 Δyaw
//   2. 计算 "每弧度偏航角的峰值变化率" = Δpeak/Δyaw（运动模型斜率）
//   3. 用中位数估计该斜率（对CFO免疫，因CFO对Δyaw的贡献可忽略）
//   4. 残差 = Δpeak - slope_yaw * Δyaw = 纯CFO分量（每帧）
//   5. 对残差再取IQR中位数 → 即 CFO slope
// ============================================================
std::pair<float, float> AcousticAlgo::estimateClockDrift(
        const std::vector<float>& peakIndices,
        const std::vector<bool>& validMask,
        const std::vector<float>& yawAngles) {

    int n = (int)peakIndices.size();

    // 收集连续有效帧对的差分
    struct FrameDiff {
        float dPeak;   // Δpeak
        float dYaw;    // Δyaw
    };
    std::vector<FrameDiff> diffs;
    diffs.reserve(n);

    int prevValid = -1;
    for (int i = 0; i < n; ++i) {
        if (!validMask[i]) continue;
        if (prevValid >= 0 && (i - prevValid) <= 2) {
            // 只用间隔≤2帧的相邻有效帧，避免大间隔引入误差
            float dp = peakIndices[i] - peakIndices[prevValid];
            float dy = yawAngles[i] - yawAngles[prevValid];
            int gap = i - prevValid;
            // 归一化到每帧
            diffs.push_back({dp / gap, dy / gap});
        }
        prevValid = i;
    }

    if ((int)diffs.size() < 10) return {0.0f, 0.0f};

    // Step 1: 估计运动斜率 dPeak/dYaw 的中位数
    //   只用 |dYaw| 足够大的帧对（用户在移动时），避免静止时0/0
    std::vector<float> slopeEstimates;
    slopeEstimates.reserve(diffs.size());
    for (auto& d : diffs) {
        if (std::abs(d.dYaw) > 1e-5f) {  // ~0.0006°，排除几乎静止的帧
            slopeEstimates.push_back(d.dPeak / d.dYaw);
        }
    }

    float motionSlope = 0.0f;
    if (slopeEstimates.size() >= 5) {
        std::sort(slopeEstimates.begin(), slopeEstimates.end());
        motionSlope = slopeEstimates[slopeEstimates.size() / 2];
    }

    // Step 2: 计算残差 = dPeak - motionSlope * dYaw (每帧的纯CFO分量)
    std::vector<float> residuals;
    residuals.reserve(diffs.size());
    for (auto& d : diffs) {
        float resid = d.dPeak - motionSlope * d.dYaw;
        residuals.push_back(resid);
    }

    // Step 3: IQR鲁棒中位数
    std::sort(residuals.begin(), residuals.end());
    int rn = (int)residuals.size();
    float median = residuals[rn / 2];

    // IQR 滤波：去除离群值后再取均值
    float q1 = residuals[rn / 4];
    float q3 = residuals[3 * rn / 4];
    float iqr = q3 - q1;
    float loBound = q1 - 1.5f * iqr;
    float hiBound = q3 + 1.5f * iqr;

    float filteredSum = 0.0f;
    int filteredCount = 0;
    for (float r : residuals) {
        if (r >= loBound && r <= hiBound) {
            filteredSum += r;
            filteredCount++;
        }
    }

    float cfoSlope = (filteredCount > 0) ? (filteredSum / filteredCount) : median;

    // 转 PPM
    float chirpSamples = mSampleRate * PULSE_DURATION;
    float cfoPPM = cfoSlope / chirpSamples * 1e6f;

    LOGI("CFO estimation: motion_slope=%.2f samples/rad, cfo_slope=%.6f samples/frame (%.2f ppm), "
         "median=%.6f, IQR=[%.4f,%.4f], %d diffs, %d after IQR filter",
         motionSlope, cfoSlope, cfoPPM, median, loBound, hiBound,
         rn, filteredCount);

    return {cfoSlope, 0.0f};
}

// ============================================================
// 【修复 #1】时间漂移补偿 (帧间差分相位去趋势)
//
// 原理: 时钟频偏导致峰值索引线性漂移 → slope samples/frame
//       每漂移 δ 个采样点，中心频率 fc 对应的相位旋转为:
//           Δφ_drift(i) = 2π · fc · (peakIdx(i) - peakIdx_detrended(i)) / fs
//                       = 2π · fc · slope · i / fs
//       这个系统性相位旋转必须补偿掉，否则波束形成积分时帧间相位不一致
//
// 实现: 对每帧 X_i 乘以 exp(-j · Δφ_drift(i))
// ============================================================
void AcousticAlgo::compensateClockDrift(
        std::vector<std::complex<float>>& X,
        const std::vector<float>& peakIndices,
        const std::vector<bool>& validMask,
        float driftSlope) {

    int n = (int)X.size();
    float centerFreq = (F_START + F_END) / 2.0f;

    // 找第一个有效帧作为参考
    int refIdx = -1;
    for (int i = 0; i < n; ++i) {
        if (validMask[i]) { refIdx = i; break; }
    }
    if (refIdx < 0) return;

    float refPeak = peakIndices[refIdx];

    for (int i = 0; i < n; ++i) {
        if (!validMask[i]) continue;

        // ① 距离对齐补偿（核心新增）：
        //    去除每帧因距离不同引起的绝对传播相位差
        //    Δφ_range(i) = 2π·fc·(τ_i - τ_ref) = 2π·fc·(peak_i - peak_ref)/fs
        float rangeSamples = peakIndices[i] - refPeak;
        float rangePhase   = 2.0f * PI * centerFreq * rangeSamples / (float)mSampleRate;

        // ② CFO补偿（driftSlope已被限幅，通常极小甚至为0）
        float cfoSamples = driftSlope * (float)(i - refIdx);
        float cfoPhase   = 2.0f * PI * centerFreq * cfoSamples / (float)mSampleRate;

        // 同时去除两种相位（距离对齐 + CFO）
        X[i] *= std::polar(1.0f, -(rangePhase + cfoPhase));
    }
}

// ============================================================
// 【修复 #2】相位统一归一化
//
// 原理: 波束形成公式 P(θ) = |Σ X_i · exp(j·k^T·p_i)|²
//       需要每个 X_i 只编码"方向相关的相位差异"
//       但原始 X_i 包含:
//         (a) 声源到阵元的传播相位 → 这正是方向信息 ✓
//         (b) 绝对传播距离的公共相位 → 所有帧共享，不影响 ✓
//         (c) 幅度差异（近距离回声强、远距离弱）→ 会让少数帧主导波束 ✗
//         (d) 匹配滤波残余相位偏移 → 帧间不一致 ✗
//
// 解法:
//   Step 1: 幅度归一化 → X_i / |X_i| → 所有帧等权贡献
//   Step 2: 去除第0帧参考相位 → X_i · exp(-j·φ_0) → 统一相位基准
//           这样 X_i 只包含相对于参考帧的差分相位
// ============================================================
void AcousticAlgo::normalizePhase(
        std::vector<std::complex<float>>& X,
        const std::vector<bool>& validMask) {

    int n = (int)X.size();

    // 找第一个有效帧作为相位参考
    int refIdx = -1;
    for (int i = 0; i < n; ++i) {
        if (validMask[i] && std::abs(X[i]) > 1e-12f) {
            refIdx = i;
            break;
        }
    }
    if (refIdx < 0) return;

    // 参考帧的相位共轭: exp(-j·φ_ref)
    float refPhase = std::arg(X[refIdx]);
    std::complex<float> phaseRef = std::polar(1.0f, -refPhase);

    for (int i = 0; i < n; ++i) {
        if (!validMask[i]) continue;

        float amp = std::abs(X[i]);
        if (amp < 1e-12f) continue;

        // Step 1: 幅度归一化 → 单位复数
        X[i] /= amp;

        // Step 2: 去除参考相位 → 只保留帧间差分相位
        X[i] *= phaseRef;
    }
}

// ============================================================
// 核心算法: 计算波达方向 (DOA)
//
// 完整信号处理流水线:
//   1. 脉冲压缩 → 提取直达波复包络 X_i
//   2. 时钟漂移估计 (RANSAC 线性回归) → slope
//   3. 漂移补偿 → 去除系统性相位旋转
//   4. 相位归一化 → 统一幅度和相位基准
//   5. 延迟求和波束形成 → 空间谱扫描
//   6. 抛物线插值 → 亚度精度角度估计
// ============================================================
float AcousticAlgo::computeDirection() {
    if (mRawFrames.empty()) return 0.0f;

    int N = (int)mRawFrames.size();
    int usedN = std::min(N, 800); // 最多使用 800 帧

    LOGI("=== DOA Computation Start ===");
    LOGI("Total frames: %d, using: %d", N, usedN);

    // === 第一阶段: 脉冲压缩 → 提取直达波 ===
    std::vector<std::complex<float>> X(usedN, {0.0f, 0.0f});
    std::vector<float> yawAngles(usedN, 0.0f);
    std::vector<float> peakIndices(usedN, 0.0f);    // 亚采样精度峰值位置
    std::vector<float> peakAmplitudes(usedN, 0.0f);
    std::vector<bool> validFrame(usedN, false);

    int warmupFrames = 20;
    mLastPeakIdx = -1;

    // 调试输出
    string debugPath = "/storage/emulated/0/Android/data/com.example.mvdr_doa/files/debug_chirp_data.csv";
    ofstream debugFile(debugPath);
    if (debugFile.is_open()) {
        debugFile << "frame_idx,yaw_rad,peak_index,precise_peak,amplitude,phase,real,imag\n";
    }

    int validCount = 0;
    for (int i = 0; i < usedN; ++i) {
        const auto& frame = mRawFrames[i];

        std::vector<std::complex<float>> correlated = performPulseCompressionFFT(frame.audioData);
        if (correlated.empty()) continue;

        int peakIdx = findDirectPathIndex(correlated, i, warmupFrames);
        float precisePeak = parabolaInterp(correlated, peakIdx);

        std::complex<float> peakVal = correlated[peakIdx];
        float amp = std::abs(peakVal);

        // 质量门控
        if (amp < 1e-8f) continue;

        X[i] = peakVal;
        yawAngles[i] = frame.yawRad;
        peakIndices[i] = precisePeak;
        peakAmplitudes[i] = amp;
        validFrame[i] = true;
        validCount++;

        if (debugFile.is_open()) {
            debugFile << i << ","
                      << frame.yawRad << ","
                      << peakIdx << ","
                      << precisePeak << ","
                      << amp << ","
                      << std::arg(peakVal) << ","
                      << peakVal.real() << ","
                      << peakVal.imag() << "\n";
        }
    }

    if (debugFile.is_open()) debugFile.close();
    LOGI("Pulse compression: %d/%d valid frames.", validCount, usedN);

    if (validCount < 10) {
        LOGE("Too few valid frames (%d)!", validCount);
        return 0.0f;
    }

    // === 第二阶段: 时钟频偏估计 ===
    auto [driftSlope, driftIntercept] = estimateClockDrift(peakIndices, validFrame, yawAngles);

    // 转换为 PPM: slope (samples/frame) → ppm
    // 每帧间隔 = chirpSize/fs 秒, slope 就是每帧的采样漂移
    // 频偏 = slope / (chirpSize) → 相对偏差
    float chirpSamples = mSampleRate * PULSE_DURATION; // 2400
    float cfoRelative = driftSlope / chirpSamples;
    float cfoPPM = cfoRelative * 1e6f;
    LOGI("Clock drift: slope=%.6f samples/frame (%.2f ppm), intercept=%.2f",
         driftSlope, cfoPPM, driftIntercept);

    // === 第三阶段: 时钟漂移补偿 ===
    compensateClockDrift(X, peakIndices, validFrame, driftSlope);
    LOGI("Clock drift compensation applied.");

    // === 第四阶段: 相位归一化 ===
    normalizePhase(X, validFrame);
    LOGI("Phase normalization applied.");

    // 保存补偿后的数据用于调试
    string compDebugPath = "/storage/emulated/0/Android/data/com.example.mvdr_doa/files/debug_compensated.csv";
    ofstream compFile(compDebugPath);
    if (compFile.is_open()) {
        compFile << "frame_idx,yaw_rad,peak_precise,amp_orig,phase_compensated,real,imag\n";
        for (int i = 0; i < usedN; ++i) {
            if (!validFrame[i]) continue;
            compFile << i << ","
                     << yawAngles[i] << ","
                     << peakIndices[i] << ","
                     << peakAmplitudes[i] << ","
                     << std::arg(X[i]) << ","
                     << X[i].real() << ","
                     << X[i].imag() << "\n";
        }
        compFile.close();
    }

    // === 第五阶段: 延迟求和波束形成 ===
    float centerFreq = (F_START + F_END) / 2.0f;
    float kR = 2.0f * PI * centerFreq / SOUND_SPEED * mRadius;

    // 计算有效角度范围
    float minYaw = 1e9f, maxYaw = -1e9f;
    for (int i = 0; i < usedN; ++i) {
        if (!validFrame[i]) continue;
        if (yawAngles[i] < minYaw) minYaw = yawAngles[i];
        if (yawAngles[i] > maxYaw) maxYaw = yawAngles[i];
    }
    float yawSpanDeg = (maxYaw - minYaw) * 180.0f / PI;
    LOGI("Yaw span: %.1f degrees (%.3f to %.3f rad)", yawSpanDeg, minYaw, maxYaw);

    if (yawSpanDeg < 3.0f) {
        LOGE("Insufficient angular sweep (%.1f deg)!", yawSpanDeg);
        return 0.0f;
    }

    // 细粒度扫描: 0.5度步长, -90 到 +90
    int numScanPoints = 361;
    std::vector<float> spectrum(numScanPoints, 0.0f);
    float maxSpec = -1e30f;
    int bestAngleIdx = 180; // 默认 0°

    for (int si = 0; si < numScanPoints; ++si) {
        float thetaDeg = -90.0f + si * 0.5f;
        float thetaRad = thetaDeg * PI / 180.0f;

        float cosTheta = cosf(thetaRad);
        float sinTheta = sinf(thetaRad);

        std::complex<float> sum(0.0f, 0.0f);
        for (int i = 0; i < usedN; ++i) {
            if (!validFrame[i]) continue;

            float gamma = yawAngles[i];
            float phaseDiff = kR * (cosTheta * cosf(gamma) + sinTheta * sinf(gamma));
            std::complex<float> steering = std::polar(1.0f, phaseDiff);

            sum += X[i] * steering;
        }

        float power = std::norm(sum);
        spectrum[si] = power;

        if (power > maxSpec) {
            maxSpec = power;
            bestAngleIdx = si;
        }
    }

    float finalAngle = -90.0f + bestAngleIdx * 0.5f;

    // === 第六阶段: 抛物线插值精确化角度 ===
    if (bestAngleIdx > 0 && bestAngleIdx < numScanPoints - 1) {
        float a0 = spectrum[bestAngleIdx - 1];
        float a1 = spectrum[bestAngleIdx];
        float a2 = spectrum[bestAngleIdx + 1];
        float denom = a0 - 2.0f * a1 + a2;
        if (std::abs(denom) > 1e-12f) {
            float delta = 0.5f * (a0 - a2) / denom;
            delta = std::max(-0.5f, std::min(0.5f, delta));
            finalAngle += delta * 0.5f;
        }
    }

    // 保存空间谱供调试
    string specPath = "/storage/emulated/0/Android/data/com.example.mvdr_doa/files/spatial_spectrum.csv";
    ofstream specFile(specPath);
    if (specFile.is_open()) {
        specFile << "angle_deg,power\n";
        for (int si = 0; si < numScanPoints; ++si) {
            specFile << (-90.0f + si * 0.5f) << "," << spectrum[si] << "\n";
        }
        specFile.close();
    }

    // 计算主瓣宽度 (3dB) 用于诊断
    float peakPowerDB = 10.0f * log10f(maxSpec + 1e-30f);
    float threshold3dB = maxSpec * 0.5f; // -3dB
    int leftIdx = bestAngleIdx, rightIdx = bestAngleIdx;
    while (leftIdx > 0 && spectrum[leftIdx] > threshold3dB) leftIdx--;
    while (rightIdx < numScanPoints - 1 && spectrum[rightIdx] > threshold3dB) rightIdx++;
    float beamwidth3dB = (rightIdx - leftIdx) * 0.5f;

    // === 计算旁瓣 (PSLR) ===
    // 屏蔽主瓣区域后找最强旁瓣
    float sidelobeMax = 0.0f;
    for (int si = 0; si < numScanPoints; ++si) {
        if (si < leftIdx || si > rightIdx) {
            if (spectrum[si] > sidelobeMax) sidelobeMax = spectrum[si];
        }
    }
    float sidelobeDB  = 10.0f * log10f(sidelobeMax + 1e-30f);
    float pslrDB      = peakPowerDB - sidelobeDB; // 主旁瓣比

    // === 估计信噪比 ===
    // 取峰值功率 vs 所有扫描点平均功率
    float avgPower = 0.0f;
    for (int si = 0; si < numScanPoints; ++si) avgPower += spectrum[si];
    avgPower /= numScanPoints;
    float snrDB = 10.0f * log10f(maxSpec / (avgPower + 1e-30f));

    // === 填充诊断结构 ===
    mDiag.spatialSpectrum = spectrum;
    mDiag.spectrumPeakAngle = finalAngle;
    mDiag.spectrumPeakDB    = peakPowerDB;
    mDiag.sidelobeDB        = sidelobeDB;
    mDiag.sidelobeRatio     = pslrDB;
    mDiag.beamwidth3dB      = beamwidth3dB;
    mDiag.clockDriftPPM     = cfoPPM;
    mDiag.clockDriftSlope   = driftSlope;
    mDiag.totalFrames       = usedN;
    mDiag.validFrames       = validCount;
    mDiag.yawSpanDeg        = yawSpanDeg;
    mDiag.snrEstimateDB     = snrDB;
    mDiag.hasResult         = true;
    // peakIndexHistory 已在下面填充
    {
        std::vector<float> pih;
        pih.reserve(usedN);
        for (int i = 0; i < usedN; ++i) {
            if (validFrame[i]) pih.push_back(peakIndices[i]);
        }
        mDiag.peakIndexHistory = pih;
    }

    LOGI("=== DOA Result ===");
    LOGI("  Angle: %.2f deg", finalAngle);
    LOGI("  3dB Beamwidth: %.1f deg", beamwidth3dB);
    LOGI("  PSLR: %.1f dB", pslrDB);
    LOGI("  SNR: %.1f dB", snrDB);
    LOGI("  Valid frames: %d, Yaw span: %.1f deg", validCount, yawSpanDeg);
    LOGI("  Clock drift: %.2f ppm", cfoPPM);
    LOGI("  Peak power: %.1f dB", peakPowerDB);

    return finalAngle;
}

// ============================================================
// 实时轻量诊断 (每录制帧调用，不做完整波束形成)
// 更新: rangeProfile, directPathIdx, directPathAmp, multipathRatio,
//       peakIndexHistory, clockDriftPPM (实时CFO估计)
// ============================================================
void AcousticAlgo::updateLiveDiagnostics(const float* audioData, int numFrames, float yawRad) {
    if (numFrames < (int)mRefChirp.size()) return;

    // 脉冲压缩
    std::vector<float> sig(audioData, audioData + numFrames);
    auto correlated = performPulseCompressionFFT(sig);
    if (correlated.empty()) return;

    // 计算Range Profile (前200点, dB)
    int profileLen = std::min((int)correlated.size(), 200);
    std::vector<float> profile(profileLen);
    float maxAmp = 1e-30f;
    for (int i = 0; i < profileLen; ++i) {
        float a = std::abs(correlated[i]);
        profile[i] = a;
        if (a > maxAmp) maxAmp = a;
    }
    // 转dB并归一化
    for (int i = 0; i < profileLen; ++i) {
        profile[i] = 20.0f * log10f(profile[i] / maxAmp + 1e-30f);
    }

    // 寻找直达波峰值
    int searchLimit = std::min((int)correlated.size(), (int)(mSampleRate * 0.025f));
    if (searchLimit < 10) searchLimit = (int)correlated.size();
    float maxV = 0.0f; int maxI = 5;
    for (int i = 5; i < searchLimit; ++i) {
        float a = std::abs(correlated[i]);
        if (a > maxV) { maxV = a; maxI = i; }
    }

    // 亚采样精度峰值
    float precisePeak = parabolaInterp(correlated, maxI);

    // 多径能量：直达波峰值之后 10~搜索末尾的最大峰值
    float multipathMax = 0.0f;
    for (int i = maxI + 10; i < searchLimit; ++i) {
        float a = std::abs(correlated[i]);
        if (a > multipathMax) multipathMax = a;
    }
    float multipathRatioDB = 20.0f * log10f(multipathMax / (maxV + 1e-30f));

    // === 维护实时峰值历史 ===
    mLivePeakHistory.push_back(precisePeak);
    mLiveYawHistory.push_back(yawRad);
    // 限制历史长度
    if ((int)mLivePeakHistory.size() > MAX_LIVE_HISTORY) {
        mLivePeakHistory.erase(mLivePeakHistory.begin());
        mLiveYawHistory.erase(mLiveYawHistory.begin());
    }

    // === 实时CFO估计（IQR鲁棒差分法，与batch一致）===
    float liveCfoPPM = 0.0f;
    float liveCfoSlope = 0.0f;
    int liveN = (int)mLivePeakHistory.size();
    if (liveN >= 10) {
        // Step 1: 收集相邻帧差分 dPeak, dYaw
        struct LiveDiff { float dP; float dY; };
        std::vector<LiveDiff> ld;
        ld.reserve(liveN);
        for (int i = 1; i < liveN; ++i) {
            ld.push_back({
                mLivePeakHistory[i] - mLivePeakHistory[i-1],
                mLiveYawHistory[i]  - mLiveYawHistory[i-1]
            });
        }

        // Step 2: 估计运动斜率 dPeak/dYaw 的中位数（只取|dYaw|够大的）
        std::vector<float> slopeEst;
        slopeEst.reserve(ld.size());
        for (auto& d : ld) {
            if (std::abs(d.dY) > 1e-5f) {
                slopeEst.push_back(d.dP / d.dY);
            }
        }
        float motionSlope = 0.0f;
        if (slopeEst.size() >= 3) {
            std::sort(slopeEst.begin(), slopeEst.end());
            motionSlope = slopeEst[slopeEst.size() / 2];
        }

        // Step 3: 残差 = dPeak - motionSlope * dYaw
        std::vector<float> resid;
        resid.reserve(ld.size());
        for (auto& d : ld) {
            resid.push_back(d.dP - motionSlope * d.dY);
        }

        // Step 4: IQR中位数
        std::sort(resid.begin(), resid.end());
        int rn = (int)resid.size();
        float med = resid[rn / 2];
        float q1 = resid[rn / 4];
        float q3 = resid[3 * rn / 4];
        float iqr = q3 - q1;
        float lo = q1 - 1.5f * iqr;
        float hi = q3 + 1.5f * iqr;

        float fSum = 0.0f;
        int fCnt = 0;
        for (float r : resid) {
            if (r >= lo && r <= hi) { fSum += r; fCnt++; }
        }
        liveCfoSlope = (fCnt > 0) ? (fSum / fCnt) : med;

        float chirpSamples = mSampleRate * PULSE_DURATION;
        liveCfoPPM = liveCfoSlope / chirpSamples * 1e6f;
    }

    // 更新诊断（不覆盖最终结果字段，只更新实时字段）
    mDiag.rangeProfile      = profile;
    mDiag.directPathIdx     = maxI;
    mDiag.directPathAmp     = maxV;
    mDiag.multipathRatio    = multipathRatioDB;
    mDiag.totalFrames       = (int)mRawFrames.size();
    mDiag.peakIndexHistory  = mLivePeakHistory;
    mDiag.clockDriftPPM     = liveCfoPPM;
    mDiag.clockDriftSlope   = liveCfoSlope;

    // 更新偏航角范围
    if (!mRawFrames.empty()) {
        float minY = 1e9f, maxY = -1e9f;
        for (const auto& f : mRawFrames) {
            if (f.yawRad < minY) minY = f.yawRad;
            if (f.yawRad > maxY) maxY = f.yawRad;
        }
        mDiag.yawSpanDeg = (maxY - minY) * 180.0f / 3.14159265f;
    }

    // 更新有效帧计数 (live期间，基于信号强度简单估计)
    mDiag.validFrames = (int)mLivePeakHistory.size();

    // 实时SNR估计: 峰值 vs 噪底(取距离像末段平均)
    if (profileLen > 20) {
        float noiseSum = 0.0f;
        int noiseCount = 0;
        for (int i = profileLen - 20; i < profileLen; ++i) {
            noiseSum += profile[i]; // 已经是dB
            noiseCount++;
        }
        float noiseFloorDB = noiseSum / noiseCount; // 归一化后的噪底
        mDiag.snrEstimateDB = -noiseFloorDB; // 因为profile归一化后峰值=0dB
    }
}
