package org.firstinspires.ftc.teamcode.utils.panels

import com.bylazar.field.FieldManager
import com.bylazar.field.PanelsField
import com.bylazar.field.Style
import com.pedropathing.follower.Follower
import com.pedropathing.math.Pose
import com.pedropathing.paths.Path
import org.firstinspires.ftc.teamcode.constants.LocalizationConstants
import org.firstinspires.ftc.teamcode.constants.RobotDimensions
import java.lang.reflect.Method
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.sin

/**
 * Draws the robot, the starting pose, generated Pedro [Path]s and target poses on the Panels Field plugin.
 *
 * COORDINATES: input is Pedro's frame for a 141.5 x 141.5 in field (origin bottom-left, inches, radians CCW from +x).
 * The Panels PEDRO_PATHING preset assumes a 144 in field, i.e. its origin is the field center at
 * [Config.presetCenter] (72.0). We move our own center ([Config.fieldSize] / 2 = 70.75) onto it:
 *      drawn = pedro - fieldSize / 2 + presetCenter
 * If the drawing is off by a constant amount, edit [Config.presetCenter] only.
 *
 * PERFORMANCE: every buffer is allocated once in the constructor. Path geometry is sampled once when the path is
 * registered. The per-loop draw code uses no lambdas, iterators, boxing or temporary objects. Redraws are throttled
 * by [Config.updateIntervalMs]. Only the built-in Panels field image is used.
 */
class PanelsFieldDrawer(val config: Config = Config()) {

    /**
     * Everything editable lives here. Distances are inches.
     * [maxPaths], [pathSamples] and [maxTargets] size the buffers, so they are read once at construction.
     */
    class Config(
        val maxPaths: Int = 16,
        val pathSamples: Int = 24,
        val maxTargets: Int = 32,
        var robotLength: Double = RobotDimensions.ROBOT_LENGTH.inches,
        var robotWidth: Double = RobotDimensions.ROBOT_WIDTH.inches,
        var fieldSize: Double = 141.5,
        var presetCenter: Double = 70.75,
        var targetRadius: Double = 1.5,
        var headingTickLength: Double = 4.0,
        var updateIntervalMs: Long = 40L,
        var drawFollowerPath: Boolean = false,
        var robotStyle: Style = Style("#3b82f655", "#1d4ed8", 1.0),
        var headingStyle: Style = Style("#ef4444", "#ef4444", 1.5),
        var startStyle: Style = Style("#22c55e22", "#16a34a", 1.0),
        var pathStyle: Style = Style("#00000000", "#f59e0b", 1.0),
        var targetStyle: Style = Style("#a855f755", "#7e22ce", 1.0)
    )

    // ---------------------------------------------------------------- preallocated storage

    private val field: FieldManager = PanelsField.field

    private val stride = config.pathSamples.coerceAtLeast(2) + 1        // points per path
    private val pool = DoubleArray((config.maxPaths + 1) * stride * 2)  // last slot = follower's current path
    private val pointCount = IntArray(config.maxPaths + 1)
    private var pathCount = 0

    private val autoTargets = DoubleArray(config.maxTargets * 3)        // x, y, heading
    private var autoCount = 0
    private val extraTargets = DoubleArray(config.maxTargets * 3)
    private var extraCount = 0

    private val corners = DoubleArray(8)                                // scratch for robot rectangle

    private var hasStart = false
    private var startX = 0.0
    private var startY = 0.0
    private var startH = 0.0

    private var initialized = false
    private var lastDrawNs = 0L

    // Reflection handles, resolved at setup (and once per Follower class), never per draw.
    private var samplerClass: Class<*>? = null
    private var sampler: Method? = null
    private var currentPathMethod: Method? = null
    private var currentPathMethodClass: Class<*>? = null
    private var dynamicSource: Any? = null

    // ---------------------------------------------------------------- setup (allocation allowed here)

    /** Call once from OpMode initialize(). Safe to call again. */
    fun init(): PanelsFieldDrawer {
        field.setOffsets(LocalizationConstants.PEDRO_PATHING_CENTERED)
        initialized = true
        return this
    }

    fun setRobotSize(length: Double, width: Double) = apply { config.robotLength = length; config.robotWidth = width }
    fun setRobotStyle(style: Style) = apply { config.robotStyle = style }
    fun setPathStyle(style: Style) = apply { config.pathStyle = style }
    fun setStartStyle(style: Style) = apply { config.startStyle = style }
    fun setTargetStyle(style: Style) = apply { config.targetStyle = style }

    fun setStartPose(pose: Pose) = setStartPose(pose.x(), pose.y(), pose.heading())
    fun setStartPose(x: Double, y: Double, theta: Double) = apply {
        startX = x; startY = y; startH = theta; hasStart = true
    }

    fun setPaths(path: Path) = apply { clearPaths(); addPath(path) }

    fun setPaths(newPaths: Collection<Path>) = apply {
        clearPaths()
        for (p in newPaths) addPath(p)
    }

    fun addPath(path: Path) = apply {
        check(pathCount < config.maxPaths) { "PanelsFieldDrawer: more than maxPaths (${config.maxPaths}) paths; raise Config.maxPaths." }
        val slot = pathCount
        val n = samplePath(path, slot)
        if (n >= 2) {
            pathCount++
            // End of the path becomes a target pose (heading from the last segment).
            if (autoCount < config.maxTargets) {
                val b = slot * stride * 2 + (n - 1) * 2
                val a = b - 2
                val i = autoCount * 3
                autoTargets[i] = pool[b]
                autoTargets[i + 1] = pool[b + 1]
                autoTargets[i + 2] = atan2(pool[b + 1] - pool[a + 1], pool[b] - pool[a])
                autoCount++
            }
        } else {
            pointCount[slot] = 0
        }
    }

    fun clearPaths() = apply { pathCount = 0; autoCount = 0 }

    fun addTargetPose(pose: Pose) = addTargetPose(pose.x(), pose.y(), pose.heading())
    fun addTargetPose(x: Double, y: Double, theta: Double) = apply {
        if (extraCount < config.maxTargets) {
            val i = extraCount * 3
            extraTargets[i] = x; extraTargets[i + 1] = y; extraTargets[i + 2] = theta
            extraCount++
        }
    }

    fun clearTargetPoses() = apply { extraCount = 0 }

    // ---------------------------------------------------------------- update (call every loop)

    /** init_loop(): the planned route plus the robot sitting at the start pose. */
    fun updateInit() {
        if (!hasStart) return
        draw(startX, startY, startH, null)
    }

    fun update(follower: Follower) {
        if (!due()) return
        val p = follower.pose()
        val live: Any? = if (config.drawFollowerPath) currentPathOf(follower) else null
        draw(p.x(), p.y(), p.heading(), live, skipThrottle = true)
    }

    fun update(pose: Pose) = draw(pose.x(), pose.y(), pose.heading(), null)

    fun update(x: Double, y: Double, theta: Double) = draw(x, y, theta, null)

    // ---------------------------------------------------------------- drawing (no allocations from here down)

    private fun due(): Boolean {
        val now = System.nanoTime()
        if (now - lastDrawNs < config.updateIntervalMs * 1_000_000L) return false
        lastDrawNs = now
        return true
    }

    private fun draw(x: Double, y: Double, theta: Double, livePath: Any?, skipThrottle: Boolean = false) {
        if (!skipThrottle && !due()) return
        if (!initialized) init()

        // Generated paths first so the robot ends up on top.
        field.setStyle(config.pathStyle)
        for (s in 0 until pathCount) drawPolyline(s)

        if (livePath != null) {
            if (livePath !== dynamicSource) {
                dynamicSource = livePath
                pointCount[config.maxPaths] = if (livePath is Path) samplePath(livePath, config.maxPaths) else 0
            }
            drawPolyline(config.maxPaths)
        }

        // Target poses.
        field.setStyle(config.targetStyle)
        for (i in 0 until autoCount) drawTarget(autoTargets[i * 3], autoTargets[i * 3 + 1], autoTargets[i * 3 + 2])
        for (i in 0 until extraCount) drawTarget(extraTargets[i * 3], extraTargets[i * 3 + 1], extraTargets[i * 3 + 2])

        // Starting pose.
        if (hasStart) drawPoseBox(startX, startY, startH, config.startStyle)

        // Live robot.
        drawPoseBox(x, y, theta, config.robotStyle)

        field.update()
    }

    private fun drawPoseBox(x: Double, y: Double, theta: Double, body: Style) {
        val hl = config.robotLength * 0.5
        val hw = config.robotWidth * 0.5
        val c = cos(theta)
        val s = sin(theta)

        // Robot frame: +x forward, +y left. Corners: front-left, front-right, back-right, back-left.
        corners[0] = x + hl * c - hw * s; corners[1] = y + hl * s + hw * c
        corners[2] = x + hl * c + hw * s; corners[3] = y + hl * s - hw * c
        corners[4] = x - hl * c + hw * s; corners[5] = y - hl * s - hw * c
        corners[6] = x - hl * c - hw * s; corners[7] = y - hl * s + hw * c

        field.setStyle(body)
        seg(corners[0], corners[1], corners[2], corners[3])
        seg(corners[2], corners[3], corners[4], corners[5])
        seg(corners[4], corners[5], corners[6], corners[7])
        seg(corners[6], corners[7], corners[0], corners[1])

        // Heading indicator: center-to-tip line plus an arrowhead on the front face.
        val tl = hl + config.headingTickLength
        val tipX = x + tl * c
        val tipY = y + tl * s
        val wing = hw * 0.45
        field.setStyle(config.headingStyle)
        seg(x, y, tipX, tipY)
        seg(x + hl * c - wing * s, y + hl * s + wing * c, tipX, tipY)
        seg(x + hl * c + wing * s, y + hl * s - wing * c, tipX, tipY)
        circle(x, y, 0.8)
    }

    private fun drawTarget(x: Double, y: Double, h: Double) {
        circle(x, y, config.targetRadius)
        seg(x, y, x + cos(h) * config.headingTickLength, y + sin(h) * config.headingTickLength)
    }

    private fun drawPolyline(slot: Int) {
        val n = pointCount[slot]
        if (n < 2) return
        val base = slot * stride * 2
        var i = 0
        while (i < n - 1) {
            val a = base + i * 2
            seg(pool[a], pool[a + 1], pool[a + 2], pool[a + 3])
            i++
        }
    }

    private fun seg(x1: Double, y1: Double, x2: Double, y2: Double) {
        field.moveCursor(tx(x1), tx(y1))
        field.line(tx(x2), tx(y2))
    }

    private fun circle(x: Double, y: Double, r: Double) {
        field.moveCursor(tx(x), tx(y))
        field.circle(r)
    }

    /** The explicit 141.5 in transform: shift our field center onto the preset's center. */
    private fun tx(v: Double): Double = v - config.fieldSize * 0.5 + config.presetCenter

    // ---------------------------------------------------------------- setup-time helpers (reflection, may allocate)

    /** Samples [path] into pool slot [slot]; returns the number of points stored. */
    private fun samplePath(path: Path, slot: Int): Int {
        val m = findSampler(path)
        val base = slot * stride * 2
        var count = 0
        if (m != null) {
            val last = stride - 1
            for (i in 0..last) {
                val raw = try { m.invoke(path, i.toDouble() / last) } catch (_: Throwable) { null } ?: continue
                if (readXY(raw, base + count * 2)) count++
            }
        }
        pointCount[slot] = count
        return count
    }

    private fun readXY(o: Any, at: Int): Boolean {
        if (o is Pose) { pool[at] = o.x(); pool[at + 1] = o.y(); return true }
        val x = (invokeNoArg(o, "x") ?: invokeNoArg(o, "getX")) as? Number
        val y = (invokeNoArg(o, "y") ?: invokeNoArg(o, "getY")) as? Number
        if (x == null || y == null) return false
        pool[at] = x.toDouble(); pool[at + 1] = y.toDouble()
        return true
    }

    private fun invokeNoArg(o: Any, name: String): Any? = try {
        o.javaClass.methods.firstOrNull { it.name == name && it.parameterCount == 0 }?.invoke(o)
    } catch (_: Throwable) { null }

    /** Finds a "position at parameter t" accessor on Path once per Path class. Names are guesses, hence reflection. */
    private fun findSampler(path: Path): Method? {
        if (samplerClass === path.javaClass) return sampler
        val names = arrayOf("getPose", "getPoint", "getPosition", "pose", "point", "position")
        var found: Method? = null
        for (n in names) {
            found = path.javaClass.methods.firstOrNull {
                it.name == n && it.parameterCount == 1 && it.parameterTypes[0] == java.lang.Double.TYPE
            }
            if (found != null) break
        }
        samplerClass = path.javaClass
        sampler = found
        return found
    }

    /** Follower.currentPath(), resolved once per Follower class. One reflective call per redraw when enabled. */
    private fun currentPathOf(follower: Follower): Any? {
        if (currentPathMethodClass !== follower.javaClass) {
            currentPathMethodClass = follower.javaClass
            currentPathMethod = follower.javaClass.methods.firstOrNull {
                (it.name == "currentPath" || it.name == "getCurrentPath") && it.parameterCount == 0
            }
        }
        return try { currentPathMethod?.invoke(follower) } catch (_: Throwable) { null }
    }
}