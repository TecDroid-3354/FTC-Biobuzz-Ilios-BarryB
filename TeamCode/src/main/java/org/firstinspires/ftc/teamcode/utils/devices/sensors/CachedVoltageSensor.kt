package org.firstinspires.ftc.teamcode.utils.devices.sensors

import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.hardware.VoltageSensor
import com.qualcomm.robotcore.util.ElapsedTime

/**
 * Wraps the Control Hub's VoltageSensor with a timer-based cache to avoid
 * the ~2-3 ms Lynx bus penalty on every loop iteration.
 */
class CachedVoltageSensor @JvmOverloads constructor(
    hardwareMap: HardwareMap,
    hubName: String = "Control Hub",
    private val cacheDurationSeconds: Double = 0.5
) {
    private val voltageSensor: VoltageSensor
    private val cacheTimer = ElapsedTime()
    private var cachedVoltage: Double

    init {
        voltageSensor = try {
            hardwareMap.get(VoltageSensor::class.java, hubName)
        } catch (e: IllegalArgumentException) {
            // Fallback in case the Control Hub was renamed in the Robot Configuration
            hardwareMap.voltageSensor.iterator().next()
        }

        cachedVoltage = readValidVoltage(fallback = 12.0)
    }

    /**
     * Returns the cached battery voltage, refreshing from hardware only if
     * the cache interval has elapsed. Safe to access multiple times per loop.
     */
    val voltage: Double
        get() {
            if (cacheTimer.seconds() >= cacheDurationSeconds) {
                forceUpdate()
            }
            return cachedVoltage
        }

    /**
     * Forces an immediate hardware read and resets the cache timer.
     * Useful right before starting a voltage-sensitive action (e.g., flywheel spin-up).
     */
    fun forceUpdate(): Double {
        cachedVoltage = readValidVoltage(fallback = cachedVoltage)
        cacheTimer.reset()
        return cachedVoltage
    }

    /**
     * Returns a multiplier to scale motor power relative to a nominal voltage
     * (default 12.0V). Example: val adjusted = targetPower * battery.getCompensationScalar()
     */
    @JvmOverloads
    fun getCompensationScalar(nominalVoltage: Double = 12.0): Double {
        val currentVoltage = voltage
        // Guard against nonsensical/zero readings during brownouts or disconnects
        if (currentVoltage < 6.0) return 1.0
        return nominalVoltage / currentVoltage
    }

    private fun readValidVoltage(fallback: Double): Double {
        val reading = voltageSensor.voltage
        return if (reading > 0.0) reading else fallback
    }
}