package org.firstinspires.ftc.teamcode.subsystems.mecanum

import org.firstinspires.ftc.teamcode.utils.units.Distance

object MecanumConstants {

    object Identification {
        // Front right motor default name, declared in the Control HUB configuration
        const val FRONT_RIGHT_MOTOR_NAME: String            = "frontRight"

        // Back right motor default name, declared in the Control HUB configuration
        const val BACK_RIGHT_MOTOR_NAME : String            = "backRight"

        // Front left motor default name, declared in the Control HUB configuration
        const val FRONT_LEFT_MOTOR_NAME : String            = "frontLeft"

        // Back left motor default name, declared in the Control HUB configuration
        const val BACK_LEFT_MOTOR_NAME  : String            = "backLeft"

        const val PINPOINT_NAME         : String            = "pinpoint"
    }

    object Control {
        const val IS_BRAKE_MODE                         : Boolean   = false
    }

    object WeaverConfig {
        val OBSTACLE_CLEARANCE = Distance.fromInches(4.0)
        val MAX_DISTANCE_TO_FOLLOW_PATH = Distance.fromInches(1.5)
    }
}