package edu.ie415.slam

import android.content.Context
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import android.graphics.Path
import android.view.View
import kotlin.math.cos
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sin

class LivePathView(context: Context) : View(context) {
    private val pathPoints = mutableListOf<Pair<Float, Float>>()
    private var latestYawDeg: Float = 0f
    private var latestLabel: String = "Live path"

    private val bgPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        color = Color.argb(205, 13, 21, 29)
        style = Paint.Style.FILL
    }
    private val borderPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        color = Color.rgb(37, 54, 70)
        style = Paint.Style.STROKE
        strokeWidth = 2f
    }
    private val gridPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        color = Color.rgb(25, 40, 54)
        style = Paint.Style.STROKE
        strokeWidth = 1f
    }
    private val pathPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        color = Color.rgb(24, 196, 209)
        style = Paint.Style.STROKE
        strokeWidth = 4f
    }
    private val headPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        color = Color.rgb(61, 220, 151)
        style = Paint.Style.FILL
    }
    private val textPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        color = Color.rgb(230, 237, 243)
        textSize = 26f
    }
    private val drawPath = Path()

    @Synchronized
    fun resetPath() {
        pathPoints.clear()
        latestLabel = "Live path"
        postInvalidate()
    }

    @Synchronized
    fun addUpdate(update: LivePoseUpdate) {
        val x = update.x
        val y = update.y
        val z = update.z
        if (x != null && y != null && z != null) {
            pathPoints.add(x to y)
            if (pathPoints.size > 2000) {
                pathPoints.removeAt(0)
            }
            latestYawDeg = update.yawDeg ?: 0f
            val markers = if (update.visibleMarkerIds.isEmpty()) "none" else update.visibleMarkerIds.joinToString(",")
            latestLabel = String.format("(%.2f, %.2f, %.2f)m | M:%s", x, y, z, markers)
        } else {
            latestLabel = update.reason.ifEmpty { "Waiting anchor" }
        }
        postInvalidate()
    }

    @Synchronized
    override fun onDraw(canvas: Canvas) {
        super.onDraw(canvas)
        val w = width.toFloat()
        val h = height.toFloat()
        if (w <= 0f || h <= 0f) return

        canvas.drawRoundRect(1f, 1f, w - 1f, h - 1f, 14f, 14f, bgPaint)
        canvas.drawRoundRect(1f, 1f, w - 1f, h - 1f, 14f, 14f, borderPaint)

        // Subtle grid
        canvas.drawLine(w * 0.5f, 0f, w * 0.5f, h, gridPaint)
        canvas.drawLine(0f, h * 0.5f, w, h * 0.5f, gridPaint)

        if (pathPoints.isNotEmpty()) {
            var minX = Float.POSITIVE_INFINITY
            var maxX = Float.NEGATIVE_INFINITY
            var minY = Float.POSITIVE_INFINITY
            var maxY = Float.NEGATIVE_INFINITY
            for ((px, py) in pathPoints) {
                minX = min(minX, px)
                maxX = max(maxX, px)
                minY = min(minY, py)
                maxY = max(maxY, py)
            }
            val span = max(1.5f, max(maxX - minX, maxY - minY))
            val cx = 0.5f * (minX + maxX)
            val cy = 0.5f * (minY + maxY)
            val pad = 28f
            val scale = min(w - 2 * pad, h - 2 * pad) / span

            fun sx(wx: Float): Float = w * 0.5f + (wx - cx) * scale
            fun sy(wy: Float): Float = h * 0.5f - (wy - cy) * scale

            if (pathPoints.size >= 2) {
                drawPath.reset()
                pathPoints.forEachIndexed { idx, (px, py) ->
                    if (idx == 0) drawPath.moveTo(sx(px), sy(py))
                    else drawPath.lineTo(sx(px), sy(py))
                }
                canvas.drawPath(drawPath, pathPaint)
            }

            val (lx, ly) = pathPoints.last()
            val hx = sx(lx)
            val hy = sy(ly)
            val rad = Math.toRadians(latestYawDeg.toDouble())
            val dx = (cos(rad) * 11.0).toFloat()
            val dy = (-sin(rad) * 11.0).toFloat()
            canvas.drawCircle(hx, hy, 7f, headPaint)
            canvas.drawLine(hx, hy, hx + dx, hy + dy, textPaint)
        }

        canvas.drawText(latestLabel, 12f, h - 12f, textPaint)
    }
}
