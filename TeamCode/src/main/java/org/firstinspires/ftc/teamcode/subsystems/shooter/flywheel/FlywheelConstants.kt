package org.firstinspires.ftc.teamcode.subsystems.shooter.flywheel

import com.seattlesolvers.solverslib.hardware.motors.Motor
import com.seattlesolvers.solverslib.util.InterpLUT
import org.firstinspires.ftc.teamcode.utils.configurations.OpMotorExConfiguration
import org.firstinspires.ftc.teamcode.utils.controllers.Polynomials
import org.firstinspires.ftc.teamcode.utils.devices.configurations.genericConfigurations.GenericMotorConfiguration
import org.firstinspires.ftc.teamcode.utils.devices.configurations.motorControlModeConfiguration.MotorPercentageModeConfiguration
import org.firstinspires.ftc.teamcode.utils.units.AngularVelocity

object FlywheelConstants {

    object Identification {
        const val FLYWHEEL_LEAD_MOTOR_ID = "flywheelLeadMotor"
        const val FLYWHEEL_FOLLOWER_MOTOR_ID = "flywheelFollowerMotor"
    }

    object Mechanical {
        const val GEAR_RATIO = (75.0 / 50.0)
        val VELOCITY_TARGET_THRESHOLD = AngularVelocity.fromRpm(500.0)
    }

    object Interpolation {
        val SCORING_HIVE_INTERPOLATED_LUT: InterpLUT = InterpLUT()
            .add(0.75, 1720.0) // Validated
            .add(1.00, 1745.0) // Validated
            .add(1.25, 1770.0)
            .add(1.50, 1790.0)
    }


    object Control {
        const val BANG_BANG_BOOST = 0.005

        val CONTROLLER_SWITCH_TOLERANCE = AngularVelocity.fromRpm(160.0)

        const val ALPHA = 0.4
    }

    object Configuration {
        private const val INVERTED = true

        private const val MAX_POWER = 1.0

        private val zeroPowerBehavior = Motor.ZeroPowerBehavior.FLOAT

        private val motorGenericConfiguration = GenericMotorConfiguration()
            .withInverted(INVERTED)
            .withGearRatio(Mechanical.GEAR_RATIO)
            .withZeroPowerBehavior(zeroPowerBehavior)

        private val percentageModeConfiguration = MotorPercentageModeConfiguration()
            .withMaxPower(MAX_POWER)

        val motorsConfiguration = OpMotorExConfiguration()
            .withGenericMotorConfiguration(motorGenericConfiguration)
            .withControlModeConfiguration(percentageModeConfiguration)
    }
    object StoredPolynomials {
        val scoringPolynomial : Result<Polynomials> = Polynomials.of(2, -218.942, 590.854, 1290.0)
        val ToFPolynomial : Result<Polynomials> = Polynomials.of(2,0.06903, -0.05319, 0.25993)
    }
}