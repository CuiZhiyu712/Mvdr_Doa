package com.example.mvdr_doa

import android.Manifest
import android.content.pm.PackageManager
import android.os.Handler
import android.os.Looper
import androidx.appcompat.app.AppCompatActivity
import android.os.Bundle
import android.util.Log
import android.widget.Button
import android.widget.TextView
import android.widget.Toast
import androidx.core.app.ActivityCompat
import androidx.core.content.ContextCompat
import java.io.File

class MainActivity : AppCompatActivity() {

    private lateinit var statusText: TextView
    private lateinit var diagnosticsView: DiagnosticsView
    private lateinit var btnSave: Button
    private lateinit var sensorHandler: SensorHandler

    private var isRecording = false
    private var isShowingResult = false
    private val TAG = "SonarApp"

    // 实时刷新诊断面板 (200ms 间隔)
    private val diagHandler = Handler(Looper.getMainLooper())
    private val diagRunnable = object : Runnable {
        override fun run() {
            refreshDiagnostics()
            if (isRecording) diagHandler.postDelayed(this, 200)
        }
    }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_main)

        statusText      = findViewById(R.id.sample_text)
        diagnosticsView = findViewById(R.id.diagnostics_view)
        btnSave         = findViewById(R.id.btn_save)
        val btnStart    = findViewById<Button>(R.id.btn_start)

        sensorHandler = SensorHandler(this)

        sensorHandler.onAngleUpdate = { degree ->
            if (!isShowingResult) {
                runOnUiThread {
                    val dir = when {
                        degree > 1.0  -> "→ 右"
                        degree < -1.0 -> "左 ←"
                        else          -> "•"
                    }
                    statusText.text = "录制中  偏航角: ${"%.1f".format(degree)}°  $dir"
                }
            }
        }

        sensorHandler.onNativePush = { timestamp, yawRad ->
            if (isRecording) sendSensorData(timestamp, yawRad)
        }

        btnStart.setOnClickListener { toggleRecording(btnStart) }

        btnSave.setOnClickListener {
            saveData()
            Toast.makeText(this, "文件已保存至应用外部存储", Toast.LENGTH_SHORT).show()
        }

        if (checkPermission()) initAudio()
    }

    // ----------------------------------------------------------------
    private fun toggleRecording(btn: Button) {
        if (!isRecording) {
            isShowingResult = false
            btnSave.isEnabled = false
            if (startRecording()) {
                isRecording = true
                btn.text = "■ 停止录制"
                btn.backgroundTintList =
                    android.content.res.ColorStateList.valueOf(android.graphics.Color.parseColor("#C62828"))
                sensorHandler.start()
                sensorHandler.resetZero()
                diagHandler.postDelayed(diagRunnable, 200)
                statusText.text = "录制中…"
            } else {
                Toast.makeText(this, "音频启动失败！", Toast.LENGTH_SHORT).show()
            }
        } else {
            isRecording = false
            diagHandler.removeCallbacks(diagRunnable)
            btn.text = "▶ 开始录制"
            btn.backgroundTintList =
                android.content.res.ColorStateList.valueOf(android.graphics.Color.parseColor("#1565C0"))
            stopRecording()
            sensorHandler.stop()

            val angle = getCalculatedResult()
            isShowingResult = true

            refreshDiagnostics()

            statusText.text = "✔ 结果: ${"%.1f".format(angle)}°  " +
                    "| 主瓣宽: ${"%.1f".format(diagnosticsView.beamwidth3dB)}°  " +
                    "| 信噪比: ${"%.1f".format(diagnosticsView.snrEstimateDB)}dB"

            btnSave.isEnabled = true
        }
    }

    // ----------------------------------------------------------------
    /** 从 C++ 读取 AlgoDiagnostics 并推送给 DiagnosticsView */
    private fun refreshDiagnostics() {
        val raw = getAlgoDiagnostics() ?: return
        if (raw.isEmpty()) return

        var idx = 0
        fun next() = if (idx < raw.size) raw[idx++] else 0f

        // 空间谱
        val specLen = next().toInt().coerceIn(0, 1024)
        val spectrum = FloatArray(specLen) { next() }
        val peakAngle   = next()
        val peakDB      = next()
        val sidelobeDB  = next()
        val pslr        = next()
        val bw3dB       = next()

        // Range Profile
        val rpLen = next().toInt().coerceIn(0, 512)
        val rangeProfile = FloatArray(rpLen) { next() }
        val dpIdx        = next().toInt()
        val dpAmp        = next()
        val multipath    = next()

        // 峰值历史
        val phLen = next().toInt().coerceIn(0, 2048)
        val peakHist = FloatArray(phLen) { next() }

        // 综合统计
        val cfo         = next()
        val cfoSlope    = next()
        val totalF      = next().toInt()
        val validF      = next().toInt()
        val yawSpan     = next()
        val snr         = next()
        val hasResult   = next() > 0.5f

        // 从数组末尾读取实时 RMS（由 C++ onAudioReady 更新）
        val rms         = next()

        diagnosticsView.update(
            spectrum, rangeProfile, peakHist,
            dpIdx, peakAngle, peakDB, pslr, bw3dB,
            multipath, cfo, totalF, validF, yawSpan, snr, hasResult, rms
        )
    }

    // ----------------------------------------------------------------
    private fun saveData() {
        val audioFile  = File(getExternalFilesDir(null), "capture_with_imu.pcm")
        val sensorFile = File(getExternalFilesDir(null), "sensors.csv")
        saveWaveFile(audioFile.absolutePath)
        saveSensorFile(sensorFile.absolutePath)
    }

    private fun checkPermission(): Boolean {
        if (ContextCompat.checkSelfPermission(this, Manifest.permission.RECORD_AUDIO)
            != PackageManager.PERMISSION_GRANTED) {
            ActivityCompat.requestPermissions(this,
                arrayOf(Manifest.permission.RECORD_AUDIO), 100)
            return false
        }
        return true
    }

    override fun onRequestPermissionsResult(
        requestCode: Int, permissions: Array<out String>, grantResults: IntArray
    ) {
        super.onRequestPermissionsResult(requestCode, permissions, grantResults)
        if (requestCode == 100 && grantResults.isNotEmpty()
            && grantResults[0] == PackageManager.PERMISSION_GRANTED) {
            initAudio()
        }
    }

    override fun onDestroy() {
        super.onDestroy()
        diagHandler.removeCallbacks(diagRunnable)
        stopRecording()
        sensorHandler.stop()
    }

    // === JNI 接口 ===
    external fun initAudio(): Boolean
    external fun startRecording(): Boolean
    external fun stopRecording()
    external fun saveWaveFile(path: String): Boolean
    external fun saveSensorFile(path: String): Boolean
    external fun sendSensorData(timestamp: Long, yawRad: Float)
    external fun getCalculatedResult(): Float
    external fun getAlgoDiagnostics(): FloatArray?
    external fun stringFromJNI(): String

    companion object {
        init { System.loadLibrary("mvdr_doa") }
    }
}