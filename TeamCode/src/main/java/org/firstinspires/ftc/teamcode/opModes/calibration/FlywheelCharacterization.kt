package org.firstinspires.ftc.teamcode.opModes.calibration

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.util.ElapsedTime
import org.firstinspires.ftc.teamcode.subsystems.shooter.flywheel.FlywheelConstants
import org.firstinspires.ftc.teamcode.utils.devices.OpMotorEx
import kotlin.math.abs

/**
 * Flywheel characterization for TWO motors with ONE encoder.
 *
 * Both motors receive the same power. RPM is read from the motor that has the encoder
 * (set ENCODER_ON_FOLLOWER below). The fit
 *
 *      effectivePower = kS + kV * rpm        (effectivePower = power * batteryVolts / 12)
 *
 * is therefore the feedforward for the PAIR, which is how the subsystem must drive them
 * (same power on both motors). Paste kS and kV into FLYWHEEL_MOTOR_FEEDFORWARD.
 *
 * Controls:  A = start sequence | B = abort and stop motors
 * Remove all pollen from the shooter and keep everything clear of the wheel.
 *
 * FIRST RUN: if the motors are inverted relative to each other they will fight and the wheel
 * will barely spin. The OpMode checks for that at the first power step and aborts.
 */
@TeleOp(name = "Flywheel Characterization (2 motors)", group = "Tuning")
class FlywheelCharacterization : LinearOpMode() {

    private data class Sample(
        val power: Double,
        val voltage: Double,
        val rpm: Double,
        val rpmSpread: Double,
    ) {
        /** Power normalized to a 12 V battery, matching how the subsystem applies voltage compensation. */
        val effectivePower: Double get() = power * voltage / NOMINAL_VOLTAGE
    }

    private data class Fit(val kS: Double, val kV: Double, val r2: Double, val points: Int)

    override fun runOpMode() {
        // Lead motor uses the same configuration as the subsystem.
        val leadMotor = OpMotorEx(hardwareMap, FlywheelConstants.Identification.FLYWHEEL_LEAD_MOTOR_ID)
        leadMotor.applyConfigurationAndResetEncoder(FlywheelConstants.Configuration.motorsConfiguration)

        // Follower is configured here. Flip FOLLOWER_INVERTED if the motors fight each other.
        val followerMotor = OpMotorEx(hardwareMap, FlywheelConstants.Identification.FLYWHEEL_FOLLOWER_MOTOR_ID)
        followerMotor.applyConfigurationAndResetEncoder(FlywheelConstants.Configuration.motorsConfiguration)

        // Only one encoder is connected: read RPM from the motor that has it.
        val encoderMotor = if (ENCODER_ON_FOLLOWER) followerMotor else leadMotor

        val batterySensor = hardwareMap.voltageSensor.iterator().next()

        fun readRpm(): Double = abs(encoderMotor.getVelocity().get().rpm)

        fun setBothPower(p: Double) {
            leadMotor.setPower(p)
            followerMotor.setPower(p)
        }

        fun stopBoth() {
            leadMotor.setPower(0.0)
            followerMotor.setPower(0.0)
            leadMotor.stopMotor()
            followerMotor.stopMotor()
        }

        val samples = mutableListOf<Sample>()
        var fit: Fit? = null

        telemetry.addLine("Flywheel characterization (2 motors) ready")
        telemetry.addData("Encoder read from", if (ENCODER_ON_FOLLOWER) "FOLLOWER" else "LEAD")
        telemetry.addLine("Clear the shooter of pollen, then press A")
        telemetry.update()

        waitForStart()

        // Wait for A
        while (opModeIsActive() && !gamepad1.a) {
            telemetry.addLine("Press A to start (B aborts)")
            telemetry.addData("Battery V", "%.2f", batterySensor.voltage)
            telemetry.update()
        }

        var aborted = false
        var abortReason = ""

        // Power sweep
        var power = START_POWER
        var firstStep = true
        while (opModeIsActive() && !aborted && power <= END_POWER + 1e-9) {
            setBothPower(power)

            // Settle
            val settleTimer = ElapsedTime()
            while (opModeIsActive() && settleTimer.seconds() < SETTLE_SECONDS) {
                if (gamepad1.b) { aborted = true; abortReason = "B pressed"; break }
                telemetry.addLine("Settling at power %.2f (both motors)".format(power))
                telemetry.addData("RPM", "%.0f", readRpm())
                telemetry.addData("Battery V", "%.2f", batterySensor.voltage)
                telemetry.addData("Samples taken", samples.size)
                telemetry.update()
            }
            if (aborted || !opModeIsActive()) break

            // Direction sanity check: motors fighting each other => wheel barely spins
            if (firstStep) {
                firstStep = false
                if (readRpm() < MIN_SANITY_RPM) {
                    aborted = true
                    abortReason = "RPM too low at %.2f power. Motors may be fighting: flip FOLLOWER_INVERTED, or check ENCODER_ON_FOLLOWER.".format(power)
                    break
                }
            }

            // Sample
            var rpmSum = 0.0
            var voltageSum = 0.0
            var rpmMin = Double.MAX_VALUE
            var rpmMax = 0.0
            var count = 0
            val sampleTimer = ElapsedTime()
            while (opModeIsActive() && sampleTimer.seconds() < SAMPLE_SECONDS) {
                if (gamepad1.b) { aborted = true; abortReason = "B pressed"; break }
                val rpm = readRpm()
                rpmSum += rpm
                voltageSum += batterySensor.voltage
                rpmMin = minOf(rpmMin, rpm)
                rpmMax = maxOf(rpmMax, rpm)
                count++
                telemetry.addLine("Sampling at power %.2f (both motors)".format(power))
                telemetry.addData("RPM", "%.0f", rpm)
                telemetry.update()
            }
            if (aborted || count == 0) break

            samples += Sample(
                power = power,
                voltage = voltageSum / count,
                rpm = rpmSum / count,
                rpmSpread = rpmMax - rpmMin,
            )

            power += POWER_STEP
        }

        stopBoth()

        if (!aborted && samples.size >= 2) {
            fit = fitLine(samples)
        }

        // Results screen
        while (opModeIsActive()) {
            telemetry.addLine(if (aborted) "ABORTED: $abortReason" else "DONE")
            telemetry.addLine("--- Samples (power | V | RPM | spread) ---")
            for (s in samples) {
                telemetry.addLine(
                    "%.2f | %.2f V | %.0f rpm | +/-%.0f".format(s.power, s.voltage, s.rpm, s.rpmSpread / 2.0)
                )
            }

            if (fit != null) {
                telemetry.addLine("--- Fit (rpm in [%.0f, %.0f]) ---".format(MIN_FIT_RPM, MAX_FIT_RPM))
                telemetry.addData("kS", "%.5f", fit.kS)
                telemetry.addData("kV", "%.8f", fit.kV)
                telemetry.addData("R^2", "%.4f", fit.r2)
                telemetry.addData("Points used", fit.points)
                telemetry.addLine("--- Predicted 12 V power (applies to BOTH motors) ---")
                for (target in PREDICTION_RPMS) {
                    telemetry.addData("%.0f rpm".format(target), "%.3f", fit.kS + fit.kV * target)
                }
                if (fit.r2 < 0.98) telemetry.addLine("WARNING: low R^2, check for slip or a loose belt")
            } else if (!aborted) {
                telemetry.addLine("Not enough valid points to fit")
            }
            telemetry.update()
        }
    }

    /** Least-squares fit of effectivePower = kS + kV * rpm, using only points inside the useful RPM range. */
    private fun fitLine(all: List<Sample>): Fit? {
        var pts = all.filter { it.rpm in MIN_FIT_RPM..MAX_FIT_RPM }
        if (pts.size < 2) pts = all.filter { it.rpm > 200.0 }   // fallback: ignore only the dead zone
        if (pts.size < 2) return null

        val n = pts.size.toDouble()
        val sx = pts.sumOf { it.rpm }
        val sy = pts.sumOf { it.effectivePower }
        val sxx = pts.sumOf { it.rpm * it.rpm }
        val sxy = pts.sumOf { it.rpm * it.effectivePower }

        val denom = n * sxx - sx * sx
        if (abs(denom) < 1e-9) return null

        val kV = (n * sxy - sx * sy) / denom
        val kS = (sy - kV * sx) / n

        val meanY = sy / n
        val ssTot = pts.sumOf { (it.effectivePower - meanY) * (it.effectivePower - meanY) }
        val ssRes = pts.sumOf {
            val predicted = kS + kV * it.rpm
            (it.effectivePower - predicted) * (it.effectivePower - predicted)
        }
        val r2 = if (ssTot < 1e-12) 1.0 else 1.0 - ssRes / ssTot

        return Fit(kS, kV, r2, pts.size)
    }

    companion object {
        private const val NOMINAL_VOLTAGE = 12.0

        /** true if the only connected encoder is on the follower motor's port. */
        private const val ENCODER_ON_FOLLOWER = false

        // Sweep
        private const val START_POWER = 0.30
        private const val END_POWER = 0.80
        private const val POWER_STEP = 0.05

        // Timing
        private const val SETTLE_SECONDS = 3.0
        private const val SAMPLE_SECONDS = 1.5

        // Derived from the gear ratio (about 3600 RPM theoretical for 6000 RPM motors at 50/30)
        private val MAX_THEORETICAL_RPM = 6000.0 / FlywheelConstants.Mechanical.GEAR_RATIO
        private val MIN_FIT_RPM = 0.15 * MAX_THEORETICAL_RPM    // ignore static-friction dead zone
        private val MAX_FIT_RPM = 0.95 * MAX_THEORETICAL_RPM    // ignore the saturated top end
        private val MIN_SANITY_RPM = 0.10 * MAX_THEORETICAL_RPM // below this at the first step = motors fighting

        // RPMs to print predicted holding power for (your LUT range)
        private val PREDICTION_RPMS = listOf(1740.0, 1765.0, 1790.0, 1810.0)
    }
}