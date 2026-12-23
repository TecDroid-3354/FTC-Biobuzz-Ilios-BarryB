package org.firstinspires.ftc.teamcode.subsystems.indexer

import com.seattlesolvers.solverslib.hardware.motors.Motor
import org.firstinspires.ftc.teamcode.utils.configurations.OpMotorExConfiguration
import org.firstinspires.ftc.teamcode.utils.devices.configurations.genericConfigurations.GenericMotorConfiguration
import org.firstinspires.ftc.teamcode.utils.devices.configurations.motorControlModeConfiguration.MotorPercentageModeConfiguration
import org.firstinspires.ftc.teamcode.utils.units.AngularVelocity
import org.firstinspires.ftc.teamcode.utils.units.Current

// TODO Before test validate these values
object IndexerConstants {

    object Identification {
        const val INDEXER_MOTOR_ID = "indexerMotor"
    }

    object Control {
        val INDEX_POLLEN_CURRENT_THRESHOLD = Current.fromAmps(7.8)
    }

    object Mechanical {
        const val GEAR_RATIO = (60.0 / 30.0)
        val TARGET_VELOCITY_THRESHOLD = AngularVelocity.fromRpm(100.0)
    }

    object Configuration {
        private const val INVERTED = true
        private const val MAX_POWER = 1.0
        private val zeroPowerBehavior = Motor.ZeroPowerBehavior.FLOAT
        private val motorGenericConfiguration = GenericMotorConfiguration()
            .withGearRatio(Mechanical.GEAR_RATIO)
            .withInverted(INVERTED)
            .withZeroPowerBehavior(zeroPowerBehavior)

        private val percentageModeConfiguration = MotorPercentageModeConfiguration()
            .withMaxPower(MAX_POWER)

        val indexerConfiguration = OpMotorExConfiguration()
            .withGenericMotorConfiguration(motorGenericConfiguration)
            .withControlModeConfiguration(percentageModeConfiguration)
    }
}