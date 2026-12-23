package org.firstinspires.ftc.teamcode.subsystems.intake.intakeRollers

import com.seattlesolvers.solverslib.hardware.motors.Motor
import org.firstinspires.ftc.teamcode.utils.configurations.OpMotorExConfiguration
import org.firstinspires.ftc.teamcode.utils.devices.configurations.genericConfigurations.GenericMotorConfiguration
import org.firstinspires.ftc.teamcode.utils.devices.configurations.motorControlModeConfiguration.MotorPercentageModeConfiguration
import org.firstinspires.ftc.teamcode.utils.units.AngularVelocity
import org.firstinspires.ftc.teamcode.utils.units.Current

// TODO Before test validate these values
object IntakeRollersConstants {
    
    object Identification {
        const val LEAD_INTAKE_ROLLERS_MOTOR_ID = "leadRollersMotor"
    }

    object Control {
        val POLLEN_INTAKE_CURRENT_THRESHOLD = Current.fromAmps(1.4)
    }
    
    object Mechanical {
        const val GEAR_RATIO = (80.0 / 30.0)
        val TARGET_VELOCITY_THRESHOLD = AngularVelocity.fromRpm(100.0)
    }
    
    object Configuration{
        private const val LEAD_INVERTED = false
        private const val MAX_POWER = 1.0
        private val zeroPowerBehavior = Motor.ZeroPowerBehavior.FLOAT
        private val leadMotorGenericConfiguration = GenericMotorConfiguration()
            .withGearRatio(Mechanical.GEAR_RATIO)
            .withInverted(LEAD_INVERTED)
            .withZeroPowerBehavior(zeroPowerBehavior)

        private val motorPercentageModeConfiguration = MotorPercentageModeConfiguration()
            .withMaxPower(MAX_POWER)

        val leadMotorConfiguration = OpMotorExConfiguration()
            .withGenericMotorConfiguration(leadMotorGenericConfiguration)
            .withControlModeConfiguration(motorPercentageModeConfiguration)
    }
}