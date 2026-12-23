package org.firstinspires.ftc.teamcode.subsystems.turret

import org.firstinspires.ftc.teamcode.utils.devices.configurations.servoControlModeConfiguration.ServoPositionModeConfiguration
import org.firstinspires.ftc.teamcode.utils.units.Angle
import org.firstinspires.ftc.teamcode.utils.units.Voltage

// TODO Before test validate these values
object TurretConstants {

    object Identification {
        const val TURRET_LEFT_SERVO_ID = "leftTurretServo"

        const val TURRET_RIGHT_SERVO_ID = "rightTurretServo"

        const val TURRET_ABSOLUTE_ID    = "turretAbs"
    }

    object Mechanical {
        const val GEAR_RATIO = (27.0 / 44.0) * (24.0 / 41.0) * (75.0 / 45.0)

        val TURRET_ENCODER_ANGLE_OFFSET = Angle.fromDegrees(0.0)

        val turretServosRange = Angle.fromDegrees(-180.0 + 19.96)..Angle.fromDegrees(180 - 24.218)
    }

    object Configuration {
        const val LEFT_INVERTED = false
        private const val RIGHT_INVERTED = false

        val ABSOLUTE_MAX_VOLTAGE = Voltage(3.3)

        val leftTurretServoConfiguration = ServoPositionModeConfiguration()
            .withInverted(LEFT_INVERTED)
            .withRange(Mechanical.turretServosRange)

        val rightTurretServoConfiguration = leftTurretServoConfiguration
            .withInverted(RIGHT_INVERTED)
    }
}