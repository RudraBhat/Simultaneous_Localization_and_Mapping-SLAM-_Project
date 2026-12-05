package edu.ie415.slam

import android.Manifest
import android.annotation.SuppressLint
import android.app.Activity
import android.content.Intent
import android.content.pm.PackageManager
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import android.hardware.display.DisplayManager
import android.opengl.GLSurfaceView
import android.os.Build
import android.os.Bundle
import android.text.InputType
import android.view.Gravity
import android.view.Surface
import android.view.View
import android.webkit.WebSettings
import android.webkit.WebView
import android.webkit.WebViewClient
import android.widget.Button
import android.widget.EditText
import android.widget.FrameLayout
import android.widget.LinearLayout
import android.widget.TextView
import android.widget.Toast
import com.google.ar.core.ArCoreApk
import com.google.ar.core.Config
import com.google.ar.core.Session

class MainActivity : Activity(), SensorEventListener {
    private lateinit var glView: GLSurfaceView
    private lateinit var renderer: CameraRenderer
    private lateinit var captureWriter: CaptureWriter
    private lateinit var liveStreamClient: LiveStreamClient
    private lateinit var livePathView: LivePathView
    private lateinit var webView: WebView
    private lateinit var sensorManager: SensorManager
    private lateinit var displayManager: DisplayManager
    private lateinit var statusView: TextView
    private lateinit var recordView: TextView
    private lateinit var serverInput: EditText
    private lateinit var liveButton: Button
    private lateinit var dashboardButton: Button

    @Volatile
    private var arSession: Session? = null
    private var installRequested = false
    private var sensorListening = false
    private var sessionResumed = false
    private var cameraPermissionAsked = false
    private var sessionError: String? = null
    private var showingDashboard = false
    private var miniMapExpanded = false

    @Volatile
    private var lastUiUpdateNs = 0L

    @Volatile
    private var latestPoseText: String? = null

    private val displayListener = object : DisplayManager.DisplayListener {
        override fun onDisplayAdded(displayId: Int) = Unit
        override fun onDisplayRemoved(displayId: Int) = Unit
        override fun onDisplayChanged(displayId: Int) {
            if (::renderer.isInitialized) {
                renderer.notifyDisplayChanged()
            }
        }
    }

    companion object {
        private const val CAMERA_PERMISSION_REQUEST = 4101
        private const val EXPORT_REQUEST = 4102
        private const val PREFS_NAME = "ie415_slam_prefs"
        private const val PREF_SERVER_HOST = "server_host"
        private const val DEFAULT_SERVER_HOST = "127.0.0.1:8000"
    }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        window.addFlags(android.view.WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
        sensorManager = getSystemService(SENSOR_SERVICE) as SensorManager
        displayManager = getSystemService(DISPLAY_SERVICE) as DisplayManager

        liveStreamClient = LiveStreamClient(
            onConnectionState = { connected, message ->
                runOnUiThread {
                    liveButton.text = if (connected) "Disconnect" else "Stream"
                    recordView.text = message
                    if (connected && ::captureWriter.isInitialized && captureWriter.isRecording) {
                        liveStreamClient.sendSessionStart()
                    }
                    if (!connected) {
                        latestPoseText = null
                    }
                }
            },
            onPoseAck = { update ->
                if (::livePathView.isInitialized) {
                    livePathView.addUpdate(update)
                }
                val x = update.x
                val y = update.y
                val z = update.z
                latestPoseText = if (x != null && y != null && z != null) {
                    String.format("xyz=(%.2f,%.2f,%.2f)", x, y, z)
                } else {
                    update.reason
                }
            }
        )

        captureWriter = CaptureWriter(
            context = this,
            statusConsumer = { message ->
                runOnUiThread { recordView.text = message }
            },
            liveFrameConsumer = { packet ->
                liveStreamClient.sendFrame(packet)
            },
            liveImuConsumer = { ts, sensor, x, y, z, accuracy ->
                liveStreamClient.sendImu(ts, sensor, x, y, z, accuracy)
            }
        )

        buildInterface()
    }

    @SuppressLint("SetJavaScriptEnabled")
    private fun buildInterface() {
        val prefs = getSharedPreferences(PREFS_NAME, MODE_PRIVATE)
        val savedHost = prefs.getString(PREF_SERVER_HOST, DEFAULT_SERVER_HOST) ?: DEFAULT_SERVER_HOST

        val root = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            setBackgroundColor(0xFF101820.toInt())
        }

        statusView = TextView(this).apply {
            text = "Checking camera access..."
            textSize = 14f
            setTextColor(0xFFFFFFFF.toInt())
            setPadding(18, 10, 18, 6)
        }
        root.addView(statusView)

        val serverBar = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
            gravity = Gravity.CENTER_VERTICAL
            setPadding(14, 2, 14, 6)
        }
        serverInput = EditText(this).apply {
            setText(savedHost)
            hint = "Laptop IP:port (e.g. 127.0.0.1:8000)"
            inputType = InputType.TYPE_CLASS_TEXT or InputType.TYPE_TEXT_VARIATION_URI
            textSize = 13f
            setTextColor(0xFFFFFFFF.toInt())
            setHintTextColor(0xFF8FA3B8.toInt())
            setBackgroundColor(0xFF182634.toInt())
            setPadding(14, 10, 14, 10)
            layoutParams = LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1.5f)
                .apply { setMargins(0, 0, 8, 0) }
        }
        liveButton = Button(this).apply {
            text = "Stream"
            isAllCaps = false
            setOnClickListener { toggleLiveConnection() }
            layoutParams = LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 0.8f)
                .apply { setMargins(0, 0, 6, 0) }
        }
        dashboardButton = Button(this).apply {
            text = "WebView"
            isAllCaps = false
            setOnClickListener { toggleDashboardView() }
            layoutParams = LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 0.85f)
        }
        serverBar.addView(serverInput)
        serverBar.addView(liveButton)
        serverBar.addView(dashboardButton)
        root.addView(serverBar)

        val centerContainer = FrameLayout(this)

        glView = GLSurfaceView(this).apply {
            setEGLContextClientVersion(2)
            renderer = CameraRenderer(
                sessionProvider = { arSession },
                displayRotationProvider = { currentDisplayRotation() },
                frameConsumer = { frame ->
                    captureWriter.onFrame(frame)
                    val nowNs = System.nanoTime()
                    if (nowNs - lastUiUpdateNs >= 250_000_000L) {
                        lastUiUpdateNs = nowNs
                        val state = frame.camera.trackingState.name
                        val posePart = latestPoseText?.let { " | $it" } ?: ""
                        runOnUiThread {
                            statusView.text = "Tracking: " + state +
                                " | cam: " + captureWriter.frameCount +
                                " | acc: " + captureWriter.accelerometerSampleCount +
                                " | gyro: " + captureWriter.gyroscopeSampleCount +
                                posePart
                        }
                    }
                },
                errorConsumer = { message -> runOnUiThread { showError(message) } }
            )
            setRenderer(renderer)
            renderMode = GLSurfaceView.RENDERMODE_CONTINUOUSLY
        }
        centerContainer.addView(
            glView,
            FrameLayout.LayoutParams(
                FrameLayout.LayoutParams.MATCH_PARENT,
                FrameLayout.LayoutParams.MATCH_PARENT
            )
        )

        livePathView = LivePathView(this).apply {
            val density = resources.displayMetrics.density
            val miniW = (200 * density).toInt()
            val miniH = (150 * density).toInt()
            layoutParams = FrameLayout.LayoutParams(miniW, miniH, Gravity.BOTTOM or Gravity.END).apply {
                val margin = (12 * density).toInt()
                setMargins(margin, margin, margin, margin)
            }
            setOnClickListener { toggleMiniMapSize() }
        }
        centerContainer.addView(livePathView)

        webView = WebView(this).apply {
            visibility = View.GONE
            settings.javaScriptEnabled = true
            settings.domStorageEnabled = true
            settings.mixedContentMode = WebSettings.MIXED_CONTENT_ALWAYS_ALLOW
            webViewClient = WebViewClient()
        }
        centerContainer.addView(
            webView,
            FrameLayout.LayoutParams(
                FrameLayout.LayoutParams.MATCH_PARENT,
                FrameLayout.LayoutParams.MATCH_PARENT
            )
        )

        root.addView(
            centerContainer,
            LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, 0, 1f)
        )

        recordView = TextView(this).apply {
            text = "Ready. Connect live server (optional), tap Start, walk steadily, then Stop."
            textSize = 13f
            setTextColor(0xFFD9E2EC.toInt())
            setPadding(18, 8, 18, 8)
        }
        root.addView(recordView)

        val buttons = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
            gravity = Gravity.CENTER
            setPadding(8, 4, 8, 14)
        }
        buttons.addView(makeButton("Start", ::startRecording))
        buttons.addView(makeButton("Stop", ::stopRecording))
        buttons.addView(makeButton("Export ZIP", ::chooseExportLocation))
        root.addView(buttons)
        setContentView(root)
    }

    private fun toggleMiniMapSize() {
        val density = resources.displayMetrics.density
        miniMapExpanded = !miniMapExpanded
        val params = livePathView.layoutParams as FrameLayout.LayoutParams
        if (miniMapExpanded) {
            params.width = FrameLayout.LayoutParams.MATCH_PARENT
            params.height = (300 * density).toInt()
        } else {
            params.width = (200 * density).toInt()
            params.height = (150 * density).toInt()
        }
        livePathView.layoutParams = params
    }

    private fun toggleLiveConnection() {
        val hostPort = serverInput.text.toString().trim()
        getSharedPreferences(PREFS_NAME, MODE_PRIVATE)
            .edit()
            .putString(PREF_SERVER_HOST, hostPort)
            .apply()
        if (liveStreamClient.isConnected) {
            liveStreamClient.disconnect()
        } else {
            liveStreamClient.connect(hostPort)
        }
    }

    private fun toggleDashboardView() {
        showingDashboard = !showingDashboard
        if (showingDashboard) {
            val hostPort = serverInput.text.toString().trim()
                .removePrefix("http://").removePrefix("https://")
                .removePrefix("ws://").removePrefix("wss://").trimEnd('/')
            if (hostPort.isNotEmpty()) {
                webView.loadUrl("http://$hostPort/")
            }
            webView.visibility = View.VISIBLE
            livePathView.visibility = View.GONE
            dashboardButton.text = "Camera"
        } else {
            webView.visibility = View.GONE
            livePathView.visibility = View.VISIBLE
            dashboardButton.text = "WebView"
        }
    }

    private fun currentDisplayRotation(): Int {
        return if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.R) {
            display?.rotation ?: Surface.ROTATION_0
        } else {
            @Suppress("DEPRECATION")
            windowManager.defaultDisplay.rotation
        }
    }

    private fun makeButton(label: String, action: () -> Unit): Button {
        return Button(this).apply {
            text = label
            isAllCaps = false
            setOnClickListener { action() }
            layoutParams = LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f)
                .apply { setMargins(4, 0, 4, 0) }
        }
    }

    override fun onResume() {
        super.onResume()
        displayManager.registerDisplayListener(displayListener, null)
        glView.onResume()
        renderer.notifyDisplayChanged()
        if (checkSelfPermission(Manifest.permission.CAMERA) == PackageManager.PERMISSION_GRANTED) {
            cameraPermissionAsked = false
            if (arSession == null) ensureArSession() else resumeArSession()
        } else if (!cameraPermissionAsked) {
            cameraPermissionAsked = true
            requestPermissions(arrayOf(Manifest.permission.CAMERA), CAMERA_PERMISSION_REQUEST)
        } else {
            statusView.text = "Camera permission is required. Grant permission in Settings and return."
        }
    }

    override fun onPause() {
        if (captureWriter.isRecording) {
            stopRecordingInternal()
        }
        try {
            arSession?.pause()
        } catch (_: Exception) {
        }
        sessionResumed = false
        glView.onPause()
        displayManager.unregisterDisplayListener(displayListener)
        super.onPause()
    }

    private fun ensureArSession() {
        if (arSession != null) return
        try {
            val installStatus = ArCoreApk.getInstance().requestInstall(this, !installRequested)
            if (installStatus == ArCoreApk.InstallStatus.INSTALL_REQUESTED) {
                installRequested = true
                return
            }
            val newSession = Session(this)
            val config = Config(newSession).apply {
                updateMode = Config.UpdateMode.LATEST_CAMERA_IMAGE
            }
            newSession.configure(config)
            arSession = newSession
            renderer.notifyDisplayChanged()
            resumeArSession()
            sessionError = null
            statusView.text = "ARCore ready. Camera preview and sensor logger are active."
        } catch (error: Exception) {
            sessionError = error.message ?: error.javaClass.simpleName
            showError("ARCore could not start: " + sessionError)
        }
    }

    private fun resumeArSession() {
        if (sessionResumed) return
        try {
            arSession?.resume()
            sessionResumed = arSession != null
            renderer.notifyDisplayChanged()
        } catch (error: Exception) {
            sessionError = error.message ?: error.javaClass.simpleName
            showError("ARCore could not resume: " + sessionError)
        }
    }

    private fun startRecording() {
        if (captureWriter.isRecording) {
            showError("This session is already recording. Stop it before starting another.")
            return
        }
        if (captureWriter.isStopping) {
            showError("Previous recording is still finishing disk writes. Try again in a moment.")
            return
        }
        if (arSession == null) {
            ensureArSession()
            if (arSession == null) {
                showError(sessionError ?: "Allow camera access and install Google Play Services for AR.")
                return
            }
        }
        try {
            captureWriter.start()
            val accel = sensorManager.getDefaultSensor(Sensor.TYPE_ACCELEROMETER)
            val gyro = sensorManager.getDefaultSensor(Sensor.TYPE_GYROSCOPE)
            if (accel == null || gyro == null) {
                captureWriter.stop()
                showError("This phone needs both an accelerometer and gyroscope.")
                return
            }
            val accelRegistered = sensorManager.registerListener(this, accel, 10_000)
            val gyroRegistered = sensorManager.registerListener(this, gyro, 10_000)
            if (!accelRegistered || !gyroRegistered) {
                sensorManager.unregisterListener(this)
                captureWriter.stop()
                showError("Android could not start both motion sensors for this session.")
                return
            }
            sensorListening = true
            livePathView.resetPath()
            if (liveStreamClient.isConnected) {
                liveStreamClient.sendSessionStart()
            }
            recordView.text = if (liveStreamClient.isConnected) {
                "Recording locally and streaming live to laptop."
            } else {
                "Recording camera, accelerometer, and gyroscope data."
            }
            statusView.text = "Recording. Keep the phone in one camera mode and move smoothly."
        } catch (error: Exception) {
            showError("Could not start recording: " + error.message)
        }
    }

    private fun stopRecording() {
        if (!captureWriter.isRecording) {
            showError("There is no active recording to stop.")
            return
        }
        stopRecordingInternal()
    }

    private fun stopRecordingInternal() {
        if (sensorListening) {
            sensorManager.unregisterListener(this)
            sensorListening = false
        }
        if (liveStreamClient.isConnected) {
            liveStreamClient.sendSessionStop()
        }
        captureWriter.stop {
            runOnUiThread {
                recordView.text = captureWriter.latestSessionDescription()
                statusView.text = "Stopped. Export ZIP or view report on laptop."
            }
        }
    }

    private fun chooseExportLocation() {
        if (captureWriter.isRecording || captureWriter.isStopping) {
            showError("Wait for recording to stop before exporting its ZIP.")
            return
        }
        if (captureWriter.latestSessionDir == null) {
            showError("Record and stop a session before exporting.")
            return
        }
        val intent = Intent(Intent.ACTION_CREATE_DOCUMENT).apply {
            addCategory(Intent.CATEGORY_OPENABLE)
            type = "application/zip"
            putExtra(Intent.EXTRA_TITLE, captureWriter.suggestedZipName())
        }
        startActivityForResult(intent, EXPORT_REQUEST)
    }

    @Deprecated("Uses the platform document picker for broad Android compatibility.")
    override fun onActivityResult(requestCode: Int, resultCode: Int, data: Intent?) {
        super.onActivityResult(requestCode, resultCode, data)
        if (requestCode == EXPORT_REQUEST && resultCode == RESULT_OK) {
            val uri = data?.data ?: return
            recordView.text = "Creating export..."
            Thread {
                try {
                    captureWriter.exportTo(uri)
                    runOnUiThread { recordView.text = "Export complete. Move the ZIP to the laptop." }
                } catch (error: Exception) {
                    runOnUiThread { showError("Export failed: " + error.message) }
                }
            }.start()
        }
    }

    override fun onRequestPermissionsResult(
        requestCode: Int,
        permissions: Array<out String>,
        grantResults: IntArray
    ) {
        super.onRequestPermissionsResult(requestCode, permissions, grantResults)
        if (requestCode == CAMERA_PERMISSION_REQUEST) {
            if (grantResults.firstOrNull() == PackageManager.PERMISSION_GRANTED) {
                cameraPermissionAsked = false
                ensureArSession()
            } else {
                showError("Camera access is required to capture a SLAM dataset.")
            }
        }
    }

    override fun onSensorChanged(event: SensorEvent) {
        if (captureWriter.isRecording) captureWriter.onSensorSample(event)
    }

    override fun onAccuracyChanged(sensor: Sensor?, accuracy: Int) = Unit

    override fun onDestroy() {
        liveStreamClient.disconnect()
        try {
            webView.destroy()
        } catch (_: Exception) {
        }
        try {
            arSession?.close()
        } catch (_: Exception) {
        }
        arSession = null
        super.onDestroy()
    }

    private fun showError(message: String) {
        statusView.text = message
        Toast.makeText(this, message, Toast.LENGTH_LONG).show()
    }
}
