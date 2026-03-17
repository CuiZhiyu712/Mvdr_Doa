package com.example.mvdr_doa

import android.content.Context
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import android.util.Log

class SensorHandler(context: Context) : SensorEventListener {

    private val sensorManager = context.getSystemService(Context.SENSOR_SERVICE) as SensorManager
    private val rotationSensor = sensorManager.getDefaultSensor(Sensor.TYPE_GAME_ROTATION_VECTOR)

    // 回调接口：当角度变化时通知外部
    var onAngleUpdate: ((Double) -> Unit)? = null
    var onNativePush: ((Long, Float) -> Unit)? = null

    // 初始偏置，用于“归零”
    private var startYawOffset: Float = 0f
    private var isCalibrated = false

    fun start() {
        if (rotationSensor != null) {
            // 使用 FASTEST 频率，尽可能对齐音频
            sensorManager.registerListener(this, rotationSensor, SensorManager.SENSOR_DELAY_FASTEST)
        } else {
            Log.e("SensorHandler", "Game Rotation Vector sensor not available!")
        }
    }

    fun stop() {
        sensorManager.unregisterListener(this)
    }

    fun resetZero() {
        isCalibrated = false
    }

    override fun onSensorChanged(event: SensorEvent?) {
        event ?: return

        if (event.sensor.type == Sensor.TYPE_GAME_ROTATION_VECTOR) {
            val rotationMatrix = FloatArray(9)
            val orientation = FloatArray(3)

            // 1. 将四元数/旋转矢量转换为旋转矩阵
            SensorManager.getRotationMatrixFromVector(rotationMatrix, event.values)

            // 2. 转换为欧拉角 (Azimuth, Pitch, Roll)
            // orientation[0] = Azimuth (Yaw) - 绕 Z 轴旋转
            SensorManager.getOrientation(rotationMatrix, orientation)

            var currentYaw = orientation[0] // 弧度 (-PI 到 PI)

            // 3. 归零逻辑：将第一次读数设为 0 度
            if (!isCalibrated) {
                startYawOffset = currentYaw
                isCalibrated = true
            }

            // 4. 减去初始偏置，得到相对角度
            var relativeYaw = currentYaw - startYawOffset

            // 处理 -PI 到 PI 的跳变问题 (例如从 3.13 变到 -3.13)
            if (relativeYaw < -Math.PI) relativeYaw += (2 * Math.PI).toFloat()
            if (relativeYaw > Math.PI) relativeYaw -= (2 * Math.PI).toFloat()

            // 5. 通知 UI 更新 (转换为角度显示)
            val degrees = Math.toDegrees(relativeYaw.toDouble())
            onAngleUpdate?.invoke(degrees)

            // 6. 发送给 C++ (时间戳 + 弧度)
            // event.timestamp 是纳秒
            onNativePush?.invoke(event.timestamp, relativeYaw)
        }
    }

    override fun onAccuracyChanged(sensor: Sensor?, accuracy: Int) {
        // 不需要处理
    }
}