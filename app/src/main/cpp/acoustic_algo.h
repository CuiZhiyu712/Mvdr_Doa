#ifndef ACOUSTIC_SONAR_ALGO_H
#define ACOUSTIC_SONAR_ALGO_H

#include <vector>
#include <complex>
#include <utility>
#include <Eigen/Dense>
#include <unsupported/Eigen/FFT>

struct RawFrame {
    std::vector<float> audioData;
    int64_t globalIndex;       // 全局帧索引
    int64_t timestampNs;       // 精确的BOOTTIME纳秒时间戳
    float yawRad;              // 插值后的偏航角(弧度)
};

// ============================================================
// 诊断数据结构 - 供 UI 实时展示
// ============================================================
struct AlgoDiagnostics {
    // --- 空间谱 (Spatial Spectrum) ---
    std::vector<float> spatialSpectrum;   // 361点, -90°~+90°, 0.5°步长
    float spectrumPeakAngle = 0.0f;       // 峰值角度 (度)
    float spectrumPeakDB    = -100.0f;    // 峰值功率 (dB)
    float sidelobeDB        = -100.0f;    // 最强旁瓣 (dB)
    float sidelobeRatio     = 0.0f;       // 主旁瓣比 PSLR (dB)
    float beamwidth3dB      = 0.0f;       // 3dB 主瓣宽度 (度)

    // --- 脉冲压缩波形 (最后一帧 Range Profile) ---
    std::vector<float> rangeProfile;      // |correlated[i]| dB, 前200点
    int directPathIdx       = 0;          // 直达波峰值索引
    float directPathAmp     = 0.0f;       // 直达波幅度
    float multipathRatio    = 0.0f;       // 多径能量比 (多径/直达波, dB)

    // --- 峰值索引序列 (时钟漂移可视化) ---
    std::vector<float> peakIndexHistory;  // 每帧的精确峰值位置（最近N帧）
    float clockDriftPPM     = 0.0f;       // 时钟频偏估计 (ppm)
    float clockDriftSlope   = 0.0f;       // 漂移斜率 (samples/frame)

    // --- 综合统计 ---
    int   totalFrames       = 0;          // 总帧数
    int   validFrames       = 0;          // 有效帧数
    float yawSpanDeg        = 0.0f;       // 偏航角扫过范围 (度)
    float snrEstimateDB     = 0.0f;       // 信噪比估计
    bool  hasResult         = false;      // 是否已有计算结果
};

class AcousticAlgo {
public:
    AcousticAlgo();
    ~AcousticAlgo();

    void init(int sampleRate);
    void reset();

    /**
     * 推送一帧原始音频数据 + 精确的时间戳和角度
     */
    void pushRawFrame(const float* audioData, int numFrames,
                      int64_t globalIndex, int64_t timestampNs, float yawRad);

    /**
     * 计算波达方向 (DOA)
     * @return 角度(度)，正值为右，负值为左
     */
    float computeDirection();

    // 获取最新诊断数据 (线程安全拷贝)
    AlgoDiagnostics getDiagnostics() const { return mDiag; }

    // 录制过程中实时更新的轻量诊断（每帧调用，无需完整计算）
    void updateLiveDiagnostics(const float* audioData, int numFrames, float yawRad);

private:
    int mSampleRate = 48000;
    float mRadius = 0.50f;      // 手臂长度(米)，合成孔径半径

    // Chirp 参数
    const float F_START = 18000.0f;
    const float F_END   = 20000.0f;
    const float PULSE_DURATION = 0.05f; // 50ms

    std::vector<RawFrame> mRawFrames;

    // 参考Chirp模板(解析信号)
    std::vector<std::complex<float>> mRefChirp;
    // Hamming窗
    std::vector<float> mHammingWindow;

    // === FFT 相关缓存 ===
    Eigen::FFT<float> mFft;
    std::vector<std::complex<float>> mRefChirpFreq;
    size_t mCachedFftSize = 0;

    // === 峰值跟踪 ===
    int mLastPeakIdx = -1;
    float mLastPeakSmoothedIdx = -1.0f;  // 平滑后的峰值位置

    // === 实时峰值历史（用于实时CFO估计）===
    std::vector<float> mLivePeakHistory;    // 实时峰值索引序列
    std::vector<float> mLiveYawHistory;     // 对应的偏航角序列
    static constexpr int MAX_LIVE_HISTORY = 200; // 最多保留200个点

    // 诊断数据（由 computeDirection / updateLiveDiagnostics 填充）
    AlgoDiagnostics mDiag;

    void generateReferenceChirp();
    std::vector<std::complex<float>> performPulseCompressionFFT(const std::vector<float>& signal);

    /**
     * 寻找直达波峰值索引 (带跟踪与平滑)
     */
    int findDirectPathIndex(const std::vector<std::complex<float>>& correlated,
                            int frameIdx, int warmupFrames);

    /**
     * 抛物线插值精确化峰值位置
     */
    float parabolaInterp(const std::vector<std::complex<float>>& correlated, int peakIdx);

    // ============================================================
    // 【新增】相干性补偿子系统
    // ============================================================

    /**
     * 估计时钟频偏 (Clock Frequency Offset, CFO)
     * 两阶段法：先去除运动相关的距离变化，再从残差中提取线性漂移
     * @param peakIndices  每帧的亚采样精度峰值位置
     * @param validMask    帧有效标记
     * @param yawAngles    每帧的偏航角(弧度)
     * @return {slope, intercept} 线性模型参数
     */
    std::pair<float, float> estimateClockDrift(
            const std::vector<float>& peakIndices,
            const std::vector<bool>& validMask,
            const std::vector<float>& yawAngles);

    /**
     * 帧间差分相位去趋势 (Differential Phase Detrending)
     * 去除因时钟漂移引起的系统性相位旋转
     * @param X             复包络数组 (将被就地修正)
     * @param peakIndices   亚采样精度峰值位置
     * @param validMask     帧有效标记
     * @param driftSlope    时钟漂移斜率 (samples/frame)
     */
    void compensateClockDrift(
            std::vector<std::complex<float>>& X,
            const std::vector<float>& peakIndices,
            const std::vector<bool>& validMask,
            float driftSlope);

    /**
     * 相位归一化：去除绝对传播相位，只保留方向信息
     * 将所有 X_i 转为单位幅度，并减去第0帧的参考相位
     * @param X          复包络数组 (将被就地修正)
     * @param validMask  帧有效标记
     */
    void normalizePhase(
            std::vector<std::complex<float>>& X,
            const std::vector<bool>& validMask);
};

#endif // ACOUSTIC_SONAR_ALGO_H

