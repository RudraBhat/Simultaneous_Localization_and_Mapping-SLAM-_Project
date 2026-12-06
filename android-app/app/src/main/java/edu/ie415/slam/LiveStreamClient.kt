package edu.ie415.slam

import android.os.Build
import android.util.Base64
import java.util.concurrent.ConcurrentLinkedQueue
import java.util.concurrent.Executors
import java.util.concurrent.ScheduledExecutorService
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicInteger
import okhttp3.OkHttpClient
import okhttp3.Request
import okhttp3.Response
import okhttp3.WebSocket
import okhttp3.WebSocketListener
import org.json.JSONArray
import org.json.JSONObject

data class LivePoseUpdate(
    val frameCount: Int,
    val trackingState: String,
    val x: Float?,
    val y: Float?,
    val z: Float?,
    val yawDeg: Float?,
    val visibleMarkerIds: List<Int>,
    val reason: String
)

class LiveStreamClient(
    private val onConnectionState: (Boolean, String) -> Unit,
    private val onPoseAck: (LivePoseUpdate) -> Unit
) {
    private val client = OkHttpClient.Builder()
        .connectTimeout(5, TimeUnit.SECONDS)
        .readTimeout(0, TimeUnit.MILLISECONDS)
        .pingInterval(15, TimeUnit.SECONDS)
        .build()

    @Volatile
    var isConnected: Boolean = false
        private set

    @Volatile
    private var webSocket: WebSocket? = null

    private var senderExecutor: ScheduledExecutorService? = null
    private val pendingFrames = AtomicInteger(0)
    private val imuQueue = ConcurrentLinkedQueue<JSONArray>()

    fun connect(hostPort: String) {
        disconnect()
        val clean = hostPort.trim().removePrefix("http://").removePrefix("https://")
            .removePrefix("ws://").removePrefix("wss://").trimEnd('/')
        if (clean.isEmpty()) {
            onConnectionState(false, "Enter laptop host:port (e.g. 127.0.0.1:8000)")
            return
        }
        val url = "ws://$clean/ws/ingest"
        onConnectionState(false, "Connecting to $clean...")
        senderExecutor = Executors.newSingleThreadScheduledExecutor().apply {
            scheduleAtFixedRate({ flushImuBatch() }, 50, 50, TimeUnit.MILLISECONDS)
        }
        val request = Request.Builder().url(url).build()
        webSocket = client.newWebSocket(request, object : WebSocketListener() {
            override fun onOpen(webSocket: WebSocket, response: Response) {
                isConnected = true
                onConnectionState(true, "Live connected ($clean)")
            }

            override fun onMessage(webSocket: WebSocket, text: String) {
                handleServerMessage(text)
            }

            override fun onFailure(webSocket: WebSocket, t: Throwable, response: Response?) {
                isConnected = false
                onConnectionState(false, "Live disconnected: ${t.message ?: t.javaClass.simpleName}")
            }

            override fun onClosed(webSocket: WebSocket, code: Int, reason: String) {
                isConnected = false
                onConnectionState(false, "Live closed")
            }
        })
    }

    fun disconnect() {
        isConnected = false
        imuQueue.clear()
        pendingFrames.set(0)
        senderExecutor?.shutdownNow()
        senderExecutor = null
        try {
            webSocket?.close(1000, "Client disconnected")
        } catch (_: Exception) {
        }
        webSocket = null
        onConnectionState(false, "Live offline")
    }

    fun sendSessionStart() {
        val ws = webSocket ?: return
        if (!isConnected) return
        val json = JSONObject().apply {
            put("type", "session_start")
            put("device", "${Build.MANUFACTURER ?: "Android"} ${Build.MODEL ?: "Device"}")
            put("android_release", Build.VERSION.RELEASE ?: "unknown")
        }
        ws.send(json.toString())
    }

    fun sendSessionStop() {
        flushImuBatch()
        val ws = webSocket ?: return
        if (!isConnected) return
        val json = JSONObject().put("type", "session_stop")
        ws.send(json.toString())
    }

    fun sendImu(timestampNs: Long, sensor: String, x: Float, y: Float, z: Float, accuracy: Int) {
        if (!isConnected) return
        if (imuQueue.size > 500) return
        imuQueue.offer(
            JSONArray().apply {
                put(timestampNs)
                put(sensor)
                put(x.toDouble())
                put(y.toDouble())
                put(z.toDouble())
                put(accuracy)
            }
        )
    }

    fun sendFrame(packet: LiveFramePacket) {
        val ws = webSocket ?: return
        if (!isConnected) return
        // Drop excess queued frames so live telemetry stays real-time over Wi-Fi.
        if (pendingFrames.get() >= 2) return
        val executor = senderExecutor ?: return
        pendingFrames.incrementAndGet()
        try {
            executor.execute {
                try {
                    if (!isConnected) return@execute
                    val json = JSONObject().apply {
                        put("type", "frame")
                        put("timestamp_ns", packet.timestampNs)
                        put("tx", packet.tx.toDouble())
                        put("ty", packet.ty.toDouble())
                        put("tz", packet.tz.toDouble())
                        put("qx", packet.qx.toDouble())
                        put("qy", packet.qy.toDouble())
                        put("qz", packet.qz.toDouble())
                        put("qw", packet.qw.toDouble())
                        put("tracking_state", packet.trackingState)
                        put("fx", packet.fx.toDouble())
                        put("fy", packet.fy.toDouble())
                        put("cx", packet.cx.toDouble())
                        put("cy", packet.cy.toDouble())
                        put("width", packet.width)
                        put("height", packet.height)
                        put("jpeg_b64", Base64.encodeToString(packet.jpegBytes, Base64.NO_WRAP))
                    }
                    ws.send(json.toString())
                } catch (_: Exception) {
                } finally {
                    pendingFrames.decrementAndGet()
                }
            }
        } catch (_: Exception) {
            pendingFrames.decrementAndGet()
        }
    }

    private fun flushImuBatch() {
        val ws = webSocket ?: return
        if (!isConnected || imuQueue.isEmpty()) return
        val batch = JSONArray()
        var count = 0
        while (count < 60) {
            val item = imuQueue.poll() ?: break
            batch.put(item)
            count++
        }
        if (count > 0) {
            val msg = JSONObject().apply {
                put("type", "imu")
                put("samples", batch)
            }
            try {
                ws.send(msg.toString())
            } catch (_: Exception) {
            }
        }
    }

    private fun handleServerMessage(text: String) {
        try {
            val obj = JSONObject(text)
            if (obj.optString("type") != "pose_ack") return
            val pose = obj.optJSONObject("corrected_pose")
            val visArray = obj.optJSONArray("visible_marker_ids")
            val visList = mutableListOf<Int>()
            if (visArray != null) {
                for (i in 0 until visArray.length()) {
                    visList.add(visArray.getInt(i))
                }
            }
            onPoseAck(
                LivePoseUpdate(
                    frameCount = obj.optInt("frame_count", 0),
                    trackingState = obj.optString("tracking_state", "UNKNOWN"),
                    x = pose?.optDouble("x")?.toFloat(),
                    y = pose?.optDouble("y")?.toFloat(),
                    z = pose?.optDouble("z")?.toFloat(),
                    yawDeg = pose?.optDouble("yaw_deg")?.toFloat(),
                    visibleMarkerIds = visList,
                    reason = obj.optString("reason", "")
                )
            )
        } catch (_: Exception) {
        }
    }
}
