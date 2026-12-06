package edu.ie415.slam

import android.content.Context
import android.graphics.ImageFormat
import android.graphics.Rect
import android.graphics.YuvImage
import android.hardware.SensorEvent
import android.net.Uri
import android.os.Build
import com.google.ar.core.Frame
import com.google.ar.core.exceptions.NotYetAvailableException
import java.io.BufferedWriter
import java.io.ByteArrayOutputStream
import java.io.File
import java.io.FileInputStream
import java.io.FileOutputStream
import java.util.Locale
import java.util.concurrent.ExecutorService
import java.util.concurrent.Executors
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicInteger
import java.util.zip.ZipEntry
import java.util.zip.ZipOutputStream

data class LiveFramePacket(
    val timestampNs: Long,
    val tx: Float,
    val ty: Float,
    val tz: Float,
    val qx: Float,
    val qy: Float,
    val qz: Float,
    val qw: Float,
    val trackingState: String,
    val fx: Float,
    val fy: Float,
    val cx: Float,
    val cy: Float,
    val width: Int,
    val height: Int,
    val jpegBytes: ByteArray
)

class CaptureWriter(
    private val context: Context,
    private val statusConsumer: (String) -> Unit,
    private val liveFrameConsumer: ((LiveFramePacket) -> Unit)? = null,
    private val liveImuConsumer: ((Long, String, Float, Float, Float, Int) -> Unit)? = null
) {
    @Volatile
    var isRecording: Boolean = false
        private set

    @Volatile
    var isStopping: Boolean = false
        private set

    @Volatile
    var frameCount: Int = 0
        private set

    @Volatile
    var accelerometerSampleCount: Int = 0
        private set

    @Volatile
    var gyroscopeSampleCount: Int = 0
        private set

    var latestSessionDir: File? = null
        private set

    private val lifecycleLock = Any()
    private val frameWriteLock = Any()
    private val imuWriteLock = Any()
    private val inFlightImages = AtomicInteger(0)

    private var framesWriter: BufferedWriter? = null
    private var imuWriter: BufferedWriter? = null
    private var imageExecutor: ExecutorService? = null
    @Volatile
    private var lastScheduledTimestampNs = 0L

    @Throws(java.io.IOException::class)
    fun start() {
        synchronized(lifecycleLock) {
            check(!isRecording) { "A capture is already running." }
            check(!isStopping) { "Previous session is still finishing disk writes." }

            val runId = java.text.SimpleDateFormat("yyyyMMdd_HHmmss_SSS", Locale.US)
                .format(java.util.Date())
            val runDir = File(File(context.filesDir, "sessions"), "ie415_$runId")
            val imagesDir = File(runDir, "images")
            if (!imagesDir.mkdirs() && !imagesDir.isDirectory) {
                throw java.io.IOException("Could not create capture directory.")
            }

            synchronized(frameWriteLock) {
                framesWriter = File(runDir, "frames.csv").bufferedWriter().apply {
                    write(
                        "timestamp_ns,image_file,tx,ty,tz,qx,qy,qz,qw,tracking_state," +
                            "fx,fy,cx,cy,width,height\n"
                    )
                }
            }
            synchronized(imuWriteLock) {
                imuWriter = File(runDir, "imu.csv").bufferedWriter().apply {
                    write("timestamp_ns,sensor,x,y,z,accuracy\n")
                }
            }

            imageExecutor = Executors.newSingleThreadExecutor()
            latestSessionDir = runDir
            lastScheduledTimestampNs = 0L
            inFlightImages.set(0)
            frameCount = 0
            accelerometerSampleCount = 0
            gyroscopeSampleCount = 0
            isRecording = true
            statusConsumer("Recording session $runId")
        }
    }

    fun onFrame(frame: Frame) {
        if (!isRecording) return
        val timestamp = frame.timestamp
        if (lastScheduledTimestampNs != 0L && timestamp - lastScheduledTimestampNs < 100_000_000L) return
        // Bound concurrent CPU images so ARCore's image pool is never exhausted while offloading NV21/JPEG off GL thread.
        if (inFlightImages.get() >= 2) return
        val executor = imageExecutor ?: return

        val image = try {
            frame.acquireCameraImage()
        } catch (_: NotYetAvailableException) {
            return
        } catch (_: Exception) {
            return
        }

        val camera = frame.camera
        val pose = camera.pose
        val translation = pose.translation
        val quaternion = pose.rotationQuaternion
        val trackingState = camera.trackingState.name
        val intrinsics = camera.imageIntrinsics
        val focal = intrinsics.focalLength
        val principal = intrinsics.principalPoint
        val dimensions = intrinsics.imageDimensions

        lastScheduledTimestampNs = timestamp
        inFlightImages.incrementAndGet()

        try {
            executor.execute {
                try {
                    if (!isRecording) return@execute
                    val nv21 = imageToNv21(image)
                    val width = image.width
                    val height = image.height
                    image.close()

                    val jpegBytes = compressNv21ToJpeg(nv21, width, height) ?: return@execute
                    val runDir = latestSessionDir ?: return@execute

                    val index: Int
                    val filename: String
                    val relativeImagePath: String
                    synchronized(frameWriteLock) {
                        if (!isRecording) return@execute
                        index = frameCount + 1
                        filename = "frame_%06d.jpg".format(Locale.US, index)
                        relativeImagePath = "images/$filename"
                        File(runDir, relativeImagePath).writeBytes(jpegBytes)
                        val row = listOf(
                            timestamp.toString(),
                            relativeImagePath,
                            format(translation[0]),
                            format(translation[1]),
                            format(translation[2]),
                            format(quaternion[0]),
                            format(quaternion[1]),
                            format(quaternion[2]),
                            format(quaternion[3]),
                            trackingState,
                            format(focal[0]),
                            format(focal[1]),
                            format(principal[0]),
                            format(principal[1]),
                            dimensions[0].toString(),
                            dimensions[1].toString()
                        ).joinToString(",")
                        framesWriter?.write(row)
                        framesWriter?.newLine()
                        framesWriter?.flush()
                        frameCount = index
                    }

                    liveFrameConsumer?.invoke(
                        LiveFramePacket(
                            timestampNs = timestamp,
                            tx = translation[0],
                            ty = translation[1],
                            tz = translation[2],
                            qx = quaternion[0],
                            qy = quaternion[1],
                            qz = quaternion[2],
                            qw = quaternion[3],
                            trackingState = trackingState,
                            fx = focal[0],
                            fy = focal[1],
                            cx = principal[0],
                            cy = principal[1],
                            width = dimensions[0],
                            height = dimensions[1],
                            jpegBytes = jpegBytes
                        )
                    )
                } catch (_: Exception) {
                    // Skip malformed frames while keeping capture resilient.
                } finally {
                    try {
                        image.close()
                    } catch (_: Exception) {
                    }
                    inFlightImages.decrementAndGet()
                }
            }
        } catch (_: Exception) {
            try {
                image.close()
            } catch (_: Exception) {
            }
            inFlightImages.decrementAndGet()
        }
    }

    fun onSensorSample(event: SensorEvent) {
        if (!isRecording) return
        val label = when (event.sensor.type) {
            android.hardware.Sensor.TYPE_ACCELEROMETER -> "accelerometer"
            android.hardware.Sensor.TYPE_GYROSCOPE -> "gyroscope"
            else -> return
        }
        val x = event.values.getOrElse(0) { 0f }
        val y = event.values.getOrElse(1) { 0f }
        val z = event.values.getOrElse(2) { 0f }
        val accuracy = event.accuracy
        val row = listOf(
            event.timestamp.toString(),
            label,
            format(x),
            format(y),
            format(z),
            accuracy.toString()
        ).joinToString(",")

        synchronized(imuWriteLock) {
            if (!isRecording) return
            imuWriter?.write(row)
            imuWriter?.newLine()
            if (label == "accelerometer") {
                accelerometerSampleCount += 1
            } else {
                gyroscopeSampleCount += 1
            }
        }
        liveImuConsumer?.invoke(event.timestamp, label, x, y, z, accuracy)
    }

    fun stop(onStopped: (() -> Unit)? = null) {
        val executorToStop: ExecutorService?
        val dirToFinalize: File?
        synchronized(lifecycleLock) {
            if (!isRecording) {
                onStopped?.invoke()
                return
            }
            isRecording = false
            isStopping = true
            executorToStop = imageExecutor
            imageExecutor = null
            dirToFinalize = latestSessionDir
        }

        statusConsumer("Finalizing session files...")
        Thread({
            try {
                executorToStop?.shutdown()
                executorToStop?.awaitTermination(30, TimeUnit.SECONDS)
                synchronized(frameWriteLock) {
                    framesWriter?.flush()
                    framesWriter?.close()
                    framesWriter = null
                }
                synchronized(imuWriteLock) {
                    imuWriter?.flush()
                    imuWriter?.close()
                    imuWriter = null
                }
                dirToFinalize?.let { writeManifest(it) }
            } finally {
                synchronized(lifecycleLock) {
                    isStopping = false
                }
                statusConsumer(latestSessionDescription())
                onStopped?.invoke()
            }
        }, "CaptureStopWorker").start()
    }

    fun latestSessionDescription(): String {
        val folder = latestSessionDir?.name ?: "none"
        return "Session " + folder + ": " + frameCount + " camera frames, " +
            accelerometerSampleCount + " accelerometer samples, " +
            gyroscopeSampleCount + " gyroscope samples. Export its ZIP to the laptop."
    }

    fun suggestedZipName(): String {
        return (latestSessionDir?.name ?: "ie415_session") + ".zip"
    }

    @Throws(Exception::class)
    fun exportTo(uri: Uri) {
        val source = latestSessionDir ?: throw IllegalStateException("No completed session is available.")
        check(!isRecording && !isStopping) { "Wait for recording to finish stopping before exporting." }
        val temporaryZip = File(context.cacheDir, suggestedZipName())
        ZipOutputStream(FileOutputStream(temporaryZip)).use { zip ->
            val root = source.parentFile ?: source
            source.walkTopDown().filter { it.isFile }.forEach { file ->
                val relative = file.relativeTo(root).invariantSeparatorsPath
                zip.putNextEntry(ZipEntry(relative))
                FileInputStream(file).use { it.copyTo(zip) }
                zip.closeEntry()
            }
        }
        context.contentResolver.openOutputStream(uri)?.use { output ->
            FileInputStream(temporaryZip).use { it.copyTo(output) }
        } ?: throw java.io.IOException("The selected export location could not be opened.")
        temporaryZip.delete()
    }

    private fun imageToNv21(image: android.media.Image): ByteArray {
        val width = image.width
        val height = image.height
        val ySize = width * height
        val out = ByteArray(ySize + width * height / 2)
        copyPlane(image.planes[0], width, height, out, 0, 1)

        val uPlane = image.planes[1]
        val vPlane = image.planes[2]
        val u = uPlane.buffer.duplicate()
        val v = vPlane.buffer.duplicate()
        val uStart = u.position()
        val vStart = v.position()
        val chromaWidth = width / 2
        val chromaHeight = height / 2
        var outputIndex = ySize
        for (row in 0 until chromaHeight) {
            for (col in 0 until chromaWidth) {
                val vIndex = vStart + row * vPlane.rowStride + col * vPlane.pixelStride
                val uIndex = uStart + row * uPlane.rowStride + col * uPlane.pixelStride
                out[outputIndex++] = v.get(vIndex)
                out[outputIndex++] = u.get(uIndex)
            }
        }
        return out
    }

    private fun copyPlane(
        plane: android.media.Image.Plane,
        width: Int,
        height: Int,
        output: ByteArray,
        outputOffset: Int,
        outputPixelStride: Int
    ) {
        val buffer = plane.buffer.duplicate()
        val start = buffer.position()
        var outputIndex = outputOffset
        for (row in 0 until height) {
            val rowStart = start + row * plane.rowStride
            for (col in 0 until width) {
                output[outputIndex] = buffer.get(rowStart + col * plane.pixelStride)
                outputIndex += outputPixelStride
            }
        }
    }

    private fun compressNv21ToJpeg(nv21: ByteArray, width: Int, height: Int): ByteArray? {
        return ByteArrayOutputStream().use { bytes ->
            val yuv = YuvImage(nv21, ImageFormat.NV21, width, height, null)
            if (yuv.compressToJpeg(Rect(0, 0, width, height), 84, bytes)) {
                bytes.toByteArray()
            } else {
                null
            }
        }
    }

    private fun writeManifest(directory: File) {
        val model = jsonEscape(Build.MODEL ?: "unknown")
        val manufacturer = jsonEscape(Build.MANUFACTURER ?: "unknown")
        val release = jsonEscape(Build.VERSION.RELEASE ?: "unknown")
        val text = """
            {
              "format_version": 1,
              "device": "$manufacturer $model",
              "android_release": "$release",
              "camera_stream": "ARCore CPU camera image; JPEG frames sampled at approximately 10 Hz",
              "camera_pose": "ARCore physical camera pose in the session world frame",
              "frame_time": "ARCore Frame.timestamp in nanoseconds",
              "imu_time": "SensorEvent.timestamp in nanoseconds",
              "imu_axes": "Android sensor coordinate system; accelerometer in m/s^2; gyroscope in rad/s",
              "images": "images/frame_XXXXXX.jpg",
              "calibration_note": "frames.csv includes ARCore image intrinsics. Supply a separately measured distortion model in laptop/camera_calibration.json when available."
            }
        """.trimIndent()
        File(directory, "manifest.json").writeText(text)
    }

    private fun format(value: Float): String = String.format(Locale.US, "%.9g", value)

    private fun jsonEscape(value: String): String {
        return value.replace("\\", "\\\\").replace("\"", "\\\"")
    }
}
