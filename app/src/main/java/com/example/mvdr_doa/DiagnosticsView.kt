package com.example.mvdr_doa

import android.content.Context
import android.graphics.*
import android.util.AttributeSet
import android.view.View
import kotlin.math.max
import kotlin.math.min

/**
 * 实时诊断面板 View
 * 绘制四个子图：
 *  1. 空间谱 (Spatial Spectrum) - 最重要，波束形成结果
 *  2. 脉冲压缩波形 (Range Profile) - 多径可视化
 *  3. 峰值索引序列 (Peak History) - 时钟漂移可视化
 *  4. 数值统计面板
 */
class DiagnosticsView @JvmOverloads constructor(
    context: Context,
    attrs: AttributeSet? = null
) : View(context, attrs) {

    // ---- 数据 ----
    var spatialSpectrum: FloatArray = FloatArray(0)
    var rangeProfile: FloatArray = FloatArray(0)
    var peakIndexHistory: FloatArray = FloatArray(0)
    var directPathIdx: Int = 0
    var spectrumPeakAngle: Float = 0f
    var spectrumPeakDB: Float = -100f
    var sidelobeRatio: Float = 0f      // PSLR
    var beamwidth3dB: Float = 0f
    var multipathRatio: Float = 0f
    var clockDriftPPM: Float = 0f
    var totalFrames: Int = 0
    var validFrames: Int = 0
    var yawSpanDeg: Float = 0f
    var snrEstimateDB: Float = 0f
    var hasResult: Boolean = false
    var rmsDB: Float = -100f

    // ---- 画笔 ----
    private val paintBg = Paint().apply {
        color = Color.parseColor("#1A1A2E")
        style = Paint.Style.FILL
    }
    private val paintGrid = Paint().apply {
        color = Color.parseColor("#2A2A4A")
        style = Paint.Style.STROKE
        strokeWidth = 1f
    }
    private val paintAxisLabel = Paint().apply {
        color = Color.parseColor("#8888AA")
        textSize = 22f
        isAntiAlias = true
    }
    private val paintTitle = Paint().apply {
        color = Color.parseColor("#CCCCEE")
        textSize = 26f
        isFakeBoldText = true
        isAntiAlias = true
    }
    private val paintSpecLine = Paint().apply {
        color = Color.parseColor("#00E5FF")
        style = Paint.Style.STROKE
        strokeWidth = 2.5f
        isAntiAlias = true
    }
    private val paintSpecFill = Paint().apply {
        color = Color.parseColor("#1A00E5FF")
        style = Paint.Style.FILL
    }
    private val paintPeakMark = Paint().apply {
        color = Color.parseColor("#FF4081")
        style = Paint.Style.STROKE
        strokeWidth = 2f
        isAntiAlias = true
    }
    private val paintRangeLine = Paint().apply {
        color = Color.parseColor("#69F0AE")
        style = Paint.Style.STROKE
        strokeWidth = 2f
        isAntiAlias = true
    }
    private val paintDirectPath = Paint().apply {
        color = Color.parseColor("#FFEB3B")
        style = Paint.Style.STROKE
        strokeWidth = 2f
        pathEffect = DashPathEffect(floatArrayOf(8f, 4f), 0f)
    }
    private val paintDriftLine = Paint().apply {
        color = Color.parseColor("#FF9800")
        style = Paint.Style.STROKE
        strokeWidth = 2f
        isAntiAlias = true
    }
    private val paintValueGood = Paint().apply {
        color = Color.parseColor("#69F0AE")
        textSize = 26f
        isAntiAlias = true
    }
    private val paintValueWarn = Paint().apply {
        color = Color.parseColor("#FFEB3B")
        textSize = 26f
        isAntiAlias = true
    }
    private val paintValueBad = Paint().apply {
        color = Color.parseColor("#FF5252")
        textSize = 26f
        isAntiAlias = true
    }
    private val paintSeparator = Paint().apply {
        color = Color.parseColor("#3A3A5A")
        style = Paint.Style.STROKE
        strokeWidth = 1.5f
    }

    private val rectF = RectF()
    private val path = Path()

    fun update(
        spectrum: FloatArray, rangeProf: FloatArray, peakHist: FloatArray,
        dpIdx: Int, peakAngle: Float, peakDB: Float, pslr: Float, bw3dB: Float,
        multipath: Float, cfo: Float, total: Int, valid: Int,
        yawSpan: Float, snr: Float, result: Boolean, rms: Float
    ) {
        spatialSpectrum = spectrum
        rangeProfile = rangeProf
        peakIndexHistory = peakHist
        directPathIdx = dpIdx
        spectrumPeakAngle = peakAngle
        spectrumPeakDB = peakDB
        sidelobeRatio = pslr
        beamwidth3dB = bw3dB
        multipathRatio = multipath
        clockDriftPPM = cfo
        totalFrames = total
        validFrames = valid
        yawSpanDeg = yawSpan
        snrEstimateDB = snr
        hasResult = result
        rmsDB = rms
        invalidate()
    }

    override fun onDraw(canvas: Canvas) {
        super.onDraw(canvas)
        val w = width.toFloat()
        val h = height.toFloat()

        // 背景
        canvas.drawRect(0f, 0f, w, h, paintBg)

        val pad = 12f
        val halfW = w / 2f
        val halfH = h / 2f

        // 4个子图区域
        val r1 = RectF(pad, pad, halfW - pad / 2, halfH - pad / 2)               // 左上：空间谱
        val r2 = RectF(halfW + pad / 2, pad, w - pad, halfH - pad / 2)           // 右上：Range Profile
        val r3 = RectF(pad, halfH + pad / 2, halfW - pad / 2, h - pad)           // 左下：峰值历史
        val r4 = RectF(halfW + pad / 2, halfH + pad / 2, w - pad, h - pad)       // 右下：数值面板

        drawSpatialSpectrum(canvas, r1)
        drawRangeProfile(canvas, r2)
        drawPeakHistory(canvas, r3)
        drawStatsPanel(canvas, r4)
    }

    // ====================================================
    // 子图1：空间谱
    // ====================================================
    private fun drawSpatialSpectrum(canvas: Canvas, r: RectF) {
        drawPanelBg(canvas, r)
        canvas.drawText("◈ 空间功率谱", r.left + 8, r.top + 28, paintTitle)

        val data = spatialSpectrum
        if (data.isEmpty()) {
            canvas.drawText("等待数据...", r.centerX() - 40, r.centerY(), paintAxisLabel)
            return
        }

        val plotL = r.left + 40f
        val plotR = r.right - 10f
        val plotT = r.top + 36f
        val plotB = r.bottom - 28f
        val plotW = plotR - plotL
        val plotH = plotB - plotT

        // 转dB并归一化
        val maxV = data.max()
        val dbData = FloatArray(data.size) { i ->
            if (maxV > 1e-30f) 10f * Math.log10((data[i] / maxV).toDouble().coerceAtLeast(1e-10)).toFloat()
            else -60f
        }
        val minDB = -40f
        val maxDB = 0f

        // 网格线
        for (db in listOf(-30, -20, -10, 0)) {
            val y = plotB - (db - minDB) / (maxDB - minDB) * plotH
            if (y in plotT..plotB) {
                canvas.drawLine(plotL, y, plotR, y, paintGrid)
                canvas.drawText("${db}dB", r.left + 1f, y + 7f, paintAxisLabel.apply { textSize = 19f })
            }
        }
        // 角度网格
        for (ang in listOf(-90, -60, -30, 0, 30, 60, 90)) {
            val x = plotL + (ang + 90f) / 180f * plotW
            canvas.drawLine(x, plotT, x, plotB, paintGrid)
            canvas.drawText("$ang°", x - 12f, plotB + 18f, paintAxisLabel.apply { textSize = 19f })
        }

        // 绘制填充
        path.reset()
        for (i in dbData.indices) {
            val x = plotL + i.toFloat() / (dbData.size - 1) * plotW
            val normDB = ((dbData[i] - minDB) / (maxDB - minDB)).coerceIn(0f, 1f)
            val y = plotB - normDB * plotH
            if (i == 0) path.moveTo(x, plotB)
            path.lineTo(x, y)
        }
        path.lineTo(plotR, plotB)
        path.close()
        canvas.drawPath(path, paintSpecFill)

        // 绘制谱线
        path.reset()
        for (i in dbData.indices) {
            val x = plotL + i.toFloat() / (dbData.size - 1) * plotW
            val normDB = ((dbData[i] - minDB) / (maxDB - minDB)).coerceIn(0f, 1f)
            val y = plotB - normDB * plotH
            if (i == 0) path.moveTo(x, y) else path.lineTo(x, y)
        }
        canvas.drawPath(path, paintSpecLine)

        // 峰值标注
        if (hasResult) {
            val peakX = plotL + (spectrumPeakAngle + 90f) / 180f * plotW
            canvas.drawLine(peakX, plotT, peakX, plotB, paintPeakMark)
            canvas.drawText("%.1f°".format(spectrumPeakAngle), peakX - 20f, plotT + 14f,
                paintPeakMark.apply { style = Paint.Style.FILL; textSize = 22f })
        }

        // 坐标框
        canvas.drawRect(plotL, plotT, plotR, plotB, paintGrid)
    }

    // ====================================================
    // 子图2：脉冲压缩距离像
    // ====================================================
    private fun drawRangeProfile(canvas: Canvas, r: RectF) {
        drawPanelBg(canvas, r)
        canvas.drawText("◈ 距离像（脉冲压缩）", r.left + 8, r.top + 28, paintTitle)

        val data = rangeProfile
        if (data.isEmpty()) {
            canvas.drawText("等待数据...", r.centerX() - 40, r.centerY(), paintAxisLabel)
            return
        }

        val plotL = r.left + 40f
        val plotR = r.right - 10f
        val plotT = r.top + 36f
        val plotB = r.bottom - 28f
        val plotW = plotR - plotL
        val plotH = plotB - plotT

        val minDB = -50f
        val maxDB = 0f

        // 网格
        for (db in listOf(-40, -30, -20, -10, 0)) {
            val y = plotB - (db - minDB) / (maxDB - minDB) * plotH
            if (y in plotT..plotB) {
                canvas.drawLine(plotL, y, plotR, y, paintGrid)
                canvas.drawText("${db}dB", r.left + 1f, y + 7f, paintAxisLabel.apply { textSize = 19f })
            }
        }

        // 直达波峰值标注线
        val dpX = plotL + directPathIdx.toFloat() / data.size * plotW
        canvas.drawLine(dpX, plotT, dpX, plotB, paintDirectPath)

        // 绘制距离像
        path.reset()
        for (i in data.indices) {
            val x = plotL + i.toFloat() / (data.size - 1) * plotW
            val norm = ((data[i] - minDB) / (maxDB - minDB)).coerceIn(0f, 1f)
            val y = plotB - norm * plotH
            if (i == 0) path.moveTo(x, y) else path.lineTo(x, y)
        }
        canvas.drawPath(path, paintRangeLine)

        // 多径能量标注
        val mpColor = if (multipathRatio > -10f) paintValueBad else paintValueGood
        canvas.drawText(
            "多径: %.1fdB".format(multipathRatio),
            plotR - 130f, plotT + 20f, mpColor.apply { textSize = 22f }
        )

        // 直达波标签
        canvas.drawText("直达波", dpX + 3f, plotT + 20f,
            paintDirectPath.apply { style = Paint.Style.FILL; textSize = 20f })

        canvas.drawRect(plotL, plotT, plotR, plotB, paintGrid)
        canvas.drawText("← 延迟（采样点）→", plotL, plotB + 18f,
            paintAxisLabel.apply { textSize = 19f })
    }

    // ====================================================
    // 子图3：峰值索引历史（时钟漂移）
    // ====================================================
    private fun drawPeakHistory(canvas: Canvas, r: RectF) {
        drawPanelBg(canvas, r)
        canvas.drawText("◈ 峰值索引序列（时钟漂移）", r.left + 8, r.top + 28, paintTitle)

        val data = peakIndexHistory
        if (data.size < 2) {
            canvas.drawText("至少需要2帧数据...", r.centerX() - 80, r.centerY(), paintAxisLabel)
            return
        }

        val plotL = r.left + 40f
        val plotR = r.right - 10f
        val plotT = r.top + 36f
        val plotB = r.bottom - 28f
        val plotW = plotR - plotL
        val plotH = plotB - plotT

        val minV = data.min()
        val maxV = data.max()
        val range = maxV - minV
        val pad2 = if (range < 2f) 2f else range * 0.1f
        val lo = minV - pad2
        val hi = maxV + pad2

        // 网格
        canvas.drawLine(plotL, plotT, plotR, plotT, paintGrid)
        canvas.drawLine(plotL, plotB, plotR, plotB, paintGrid)
        canvas.drawLine(plotL, (plotT + plotB) / 2, plotR, (plotT + plotB) / 2, paintGrid)

        // 绘制峰值序列
        path.reset()
        for (i in data.indices) {
            val x = plotL + i.toFloat() / (data.size - 1) * plotW
            val norm = ((data[i] - lo) / (hi - lo)).coerceIn(0f, 1f)
            val y = plotB - norm * plotH
            if (i == 0) path.moveTo(x, y) else path.lineTo(x, y)
        }
        canvas.drawPath(path, paintDriftLine)

        // 拟合趋势线
        if (data.size >= 2) {
            val y0 = plotB - ((data.first() - lo) / (hi - lo)).coerceIn(0f, 1f) * plotH
            val y1 = plotB - ((data.last() - lo) / (hi - lo)).coerceIn(0f, 1f) * plotH
            canvas.drawLine(plotL, y0, plotR, y1, paintPeakMark.apply {
                pathEffect = DashPathEffect(floatArrayOf(6f, 4f), 0f)
                strokeWidth = 1.5f
            })
        }

        // 时钟频偏标注
        val cfoColor = if (Math.abs(clockDriftPPM) > 50f) paintValueBad else paintValueGood
        canvas.drawText("时钟频偏: %.1f ppm".format(clockDriftPPM), plotL, plotB + 18f,
            cfoColor.apply { textSize = 22f })

        canvas.drawRect(plotL, plotT, plotR, plotB, paintGrid)
    }

    // ====================================================
    // 子图4：数值统计面板
    // ====================================================
    private fun drawStatsPanel(canvas: Canvas, r: RectF) {
        drawPanelBg(canvas, r)
        canvas.drawText("◈ 诊断参数", r.left + 8, r.top + 28, paintTitle)

        val x1 = r.left + 12f
        val x2 = r.left + r.width() * 0.42f   // 数值列起始位置
        val x3 = r.left + r.width() * 0.72f   // 最优范围提示列
        var y = r.top + 54f
        val lineH = 30f

        fun paintFor(v: Float, good: Float, warn: Float, invert: Boolean = false): Paint {
            return when {
                invert -> if (v <= good) paintValueGood else if (v <= warn) paintValueWarn else paintValueBad
                else   -> if (v >= good) paintValueGood else if (v >= warn) paintValueWarn else paintValueBad
            }
        }

        // 状态标题
        val statusText = if (hasResult) "✔ 计算完成" else "⏺ 录制中"
        val statusPaint = if (hasResult) paintValueGood else paintValueWarn
        canvas.drawText(statusText, x1, y, statusPaint.apply { textSize = 24f; isFakeBoldText = true })
        y += lineH + 2f

        canvas.drawLine(r.left + 8, y - 6, r.right - 8, y - 6, paintSeparator)

        // 表头
        canvas.drawText("参数", x1, y, paintAxisLabel.apply { textSize = 18f; isFakeBoldText = true })
        canvas.drawText("当前值", x2, y, paintAxisLabel.apply { textSize = 18f; isFakeBoldText = true })
        canvas.drawText("最优范围", x3, y, paintAxisLabel.apply { textSize = 18f; isFakeBoldText = true })
        y += lineH - 4f

        // 波达方向角度
        canvas.drawText("波达方向:", x1, y, paintAxisLabel.apply { textSize = 22f; isFakeBoldText = false })
        val anglePaint = if (hasResult) paintValueGood else paintAxisLabel
        canvas.drawText(
            if (hasResult) "%.1f°".format(spectrumPeakAngle) else "--",
            x2, y, anglePaint.apply { textSize = 22f; isFakeBoldText = hasResult }
        )
        canvas.drawText("-90°~+90°", x3, y, paintAxisLabel.apply { textSize = 18f; isFakeBoldText = false })
        y += lineH

        // 信噪比: ≥10dB 优秀, ≥6dB 良好, <3dB 差
        canvas.drawText("信噪比:", x1, y, paintAxisLabel.apply { textSize = 22f; isFakeBoldText = false })
        canvas.drawText("%.1f dB".format(snrEstimateDB), x2, y,
            paintFor(snrEstimateDB, 10f, 6f).apply { textSize = 22f })
        canvas.drawText("≥10dB", x3, y, paintAxisLabel.apply { textSize = 18f })
        y += lineH

        // 主瓣宽度: ≤15° 优秀, ≤30° 良好, >30° 差
        canvas.drawText("主瓣宽度:", x1, y, paintAxisLabel.apply { textSize = 22f })
        canvas.drawText("%.1f°".format(beamwidth3dB), x2, y,
            paintFor(beamwidth3dB, 15f, 30f, invert = true).apply { textSize = 22f })
        canvas.drawText("≤15°", x3, y, paintAxisLabel.apply { textSize = 18f })
        y += lineH

        // 主旁瓣比: ≥13dB 优秀, ≥8dB 良好, <6dB 差
        canvas.drawText("主旁瓣比:", x1, y, paintAxisLabel.apply { textSize = 22f })
        canvas.drawText("%.1f dB".format(sidelobeRatio), x2, y,
            paintFor(sidelobeRatio, 13f, 8f).apply { textSize = 22f })
        canvas.drawText("≥13dB", x3, y, paintAxisLabel.apply { textSize = 18f })
        y += lineH

        // 多径抑制: ≤-15dB 优秀, ≤-10dB 良好, >-10dB 差
        canvas.drawText("多径抑制:", x1, y, paintAxisLabel.apply { textSize = 22f })
        canvas.drawText("%.1f dB".format(multipathRatio), x2, y,
            paintFor(multipathRatio, -15f, -10f).apply { textSize = 22f; isFakeBoldText = false })
        canvas.drawText("≤-15dB", x3, y, paintAxisLabel.apply { textSize = 18f })
        y += lineH

        // 时钟频偏: |ppm|≤20 优秀, ≤50 良好, >100 差
        canvas.drawText("时钟频偏:", x1, y, paintAxisLabel.apply { textSize = 22f })
        val absCfo = Math.abs(clockDriftPPM)
        val cfoText = when {
            absCfo < 0.01f -> "0.0 ppm"
            absCfo < 1f    -> "%.2f ppm".format(clockDriftPPM)
            absCfo < 100f  -> "%.1f ppm".format(clockDriftPPM)
            else           -> "%.0f ppm".format(clockDriftPPM)
        }
        canvas.drawText(cfoText, x2, y,
            paintFor(absCfo, 20f, 50f, invert = true).apply { textSize = 22f })
        canvas.drawText("|≤20|ppm", x3, y, paintAxisLabel.apply { textSize = 18f })
        y += lineH

        // 扫描角度范围: ≥30° 优秀, ≥15° 良好, <10° 差
        canvas.drawText("扫描范围:", x1, y, paintAxisLabel.apply { textSize = 22f })
        canvas.drawText("%.1f°".format(yawSpanDeg), x2, y,
            paintFor(yawSpanDeg, 30f, 15f).apply { textSize = 22f })
        canvas.drawText("≥30°", x3, y, paintAxisLabel.apply { textSize = 18f })
        y += lineH

        // 有效帧数: ≥70% 优秀, ≥40% 良好
        canvas.drawText("有效帧数:", x1, y, paintAxisLabel.apply { textSize = 22f })
        val ratio = if (totalFrames > 0) validFrames.toFloat() / totalFrames else 0f
        canvas.drawText("$validFrames/$totalFrames", x2, y,
            paintFor(ratio, 0.7f, 0.4f).apply { textSize = 22f })
        canvas.drawText("≥70%", x3, y, paintAxisLabel.apply { textSize = 18f })
        y += lineH

        // 麦克风电平: ≥-30dB 优秀, ≥-50dB 良好, <-60dB 差
        canvas.drawText("麦克风电平:", x1, y, paintAxisLabel.apply { textSize = 22f })
        canvas.drawText("%.1f dB".format(rmsDB), x2, y,
            paintFor(rmsDB, -30f, -50f).apply { textSize = 22f })
        canvas.drawText("≥-30dB", x3, y, paintAxisLabel.apply { textSize = 18f })
        y += lineH + 4f

        // 分割线 + 颜色图例
        canvas.drawLine(r.left + 8, y - 4, r.right - 8, y - 4, paintSeparator)
        y += 4f
        val legendSize = 18f
        canvas.drawText("■ 优秀", x1, y, paintValueGood.apply { textSize = legendSize })
        canvas.drawText("■ 一般", x1 + r.width() * 0.25f, y, paintValueWarn.apply { textSize = legendSize })
        canvas.drawText("■ 异常", x1 + r.width() * 0.50f, y, paintValueBad.apply { textSize = legendSize })
    }

    private fun drawPanelBg(canvas: Canvas, r: RectF) {
        val paint = Paint().apply {
            color = Color.parseColor("#12122A")
            style = Paint.Style.FILL
        }
        val stroke = Paint().apply {
            color = Color.parseColor("#2A2A5A")
            style = Paint.Style.STROKE
            strokeWidth = 1.5f
        }
        canvas.drawRoundRect(r, 8f, 8f, paint)
        canvas.drawRoundRect(r, 8f, 8f, stroke)
    }
}
