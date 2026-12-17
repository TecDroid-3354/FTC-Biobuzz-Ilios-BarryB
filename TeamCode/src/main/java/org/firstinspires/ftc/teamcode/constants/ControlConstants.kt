package org.firstinspires.ftc.teamcode.constants

import com.bylazar.configurables.annotations.Configurable
import com.qualcomm.robotcore.hardware.PIDCoefficients
import com.seattlesolvers.solverslib.controller.wpilibcontroller.SimpleMotorFeedforward
import org.firstinspires.ftc.teamcode.subsystems.indexer.IndexerConstants
import org.firstinspires.ftc.teamcode.subsystems.intake.intakeRollers.IntakeRollersConstants
import org.firstinspires.ftc.teamcode.subsystems.shooter.flywheel.FlywheelConstants
import org.firstinspires.ftc.teamcode.utils.units.Angle
import org.firstinspires.ftc.teamcode.utils.units.AngularVelocity
import org.firstinspires.ftc.teamcode.utils.units.Time

val panelsMode = true

object DriveMultipliers {
    const val FORWARD_VELOCITY_MULTIPLIER           : Double    = -1.0
    const val LATERAL_VELOCITY_MULTIPLIER           : Double    = 1.0
    const val TURN_VELOCITY_MULTIPLIER              : Double    = 1.0
    const val CONTROLLER_SOTM_LINEAR_MULTIPLIER     : Double    = 0.5
    const val CONTROLLER_SOTM_ANGULAR_MULTIPLIER    : Double    = 0.6
}

// TODO edit tolerances if needed
object SubsystemTolerances {
    val FLYWHEEL_RPM_TOLERANCE = AngularVelocity.fromRpm(60.0)
    val FLYWHEEL_HARD_STOP_ANGLE_TOLERANCE = Angle.fromDegrees(30.0)
    val HOOD_ANGLE_TOLERANCE = Angle.fromDegrees(1.0)
    val DROP_DOWN_ANGLE_TOLERANCE = Angle.fromDegrees(1.0)
    val INTAKE_ROLLERS_RPM_TOLERANCE = AngularVelocity.fromRpm(20.0)
    val TURRET_ANGLE_TOLERANCE = Angle.fromDegrees(1.5)
    val INDEXER_RPM_TOLERANCE = AngularVelocity.fromRpm(20.0)
    val STEPPED_INDEX_TIME_FOR_STOP = Time.fromSeconds(0.22)
}

// TODO Get actual limits
object SubsystemLimits {
    val INTAKE_ROLLERS_MAX_VELOCITY = AngularVelocity(6000.0 / IntakeRollersConstants.Mechanical.GEAR_RATIO)
    val DROP_DOWN_ANGLE_LIMITS = Angle.fromDegrees(0.0)..Angle.fromDegrees(90.0)
    val FLYWHEEL_MAX_VELOCITY = AngularVelocity(0.0).rpm..AngularVelocity(6000.0 / FlywheelConstants.Mechanical.GEAR_RATIO).rpm
    val HOOD_ANGLE_LIMITS = Angle(0.0)..Angle.fromDegrees(25.0)
    val TURRET_ANGLE_LIMITS = Angle.fromDegrees(-180.0)..Angle.fromDegrees(180.0)
    val INDEXER_MAX_VELOCITY = AngularVelocity(6000.0 / IndexerConstants.Mechanical.GEAR_RATIO)
    val FLYWHEEL_HARD_STOP_LIMITS = Angle(0.0)..Angle.fromDegrees(180.0)
}

// TODO Get actual target values
object SubsystemPresetTargets {
    // Intake Rollers Preset RPM Targets //
    val INTAKE_ROLLERS_PRESET_POWER = 0.9
    val INTAKE_ROLLERS_REVERSED_POWER = -0.15

    // Intake Deploy Preset Angle Targets //
    val DROP_DOWN_FLOOR_ANGLE = Angle.fromDegrees(0.0)
    val DROP_DOWN_FLOWER_ANGLE = Angle.fromDegrees(90.0)

    // Shooter Preset RPM Targets //
    val FLYWHEEL_IDLE_AUTO_RPM = AngularVelocity.fromRpm(1300.0)
    val FLYWHEEL_IDLE_RPM = AngularVelocity.fromRpm(1350.0)
    val FLYWHEEL_PRESET_SHOOTING_RPM = AngularVelocity.fromRpm(1780.0)
    val FLYWHEEL_PRESET_SHOOTING_AUTO_RPM = AngularVelocity.fromRpm(1780.0)

    // Hood Preset Angle Targets //
    val HOOD_AUTO_PRESET_ANGLE = Angle.fromDegrees(22.0)
    val HOOD_PRESET_ANGLE = Angle.fromDegrees(22.0)
    val HOOD_HOME_ANGLE = Angle.fromDegrees(0.0)

    // Turret Preset Angle Targets //
    val TURRET_HOME_ANGLE = Angle.fromDegrees(180.0)

    // Indexer Preset RPM Targets //
    val INDEXER_PRESET_SHOOTING_POWER = -0.79
    // Safety
    val INDEXER_PRESET_IDLE_POWER = -0.45
    val INDEXER_REVERSED_POWER = 0.08

    // Flywheel Hard Stop Preset Angle Targets //
    val FLYWHEEL_HARD_STOP_CLEARING_ANGLE = Angle.fromDegrees(180.0)
    val FLYWHEEL_HARD_STOP_BLOCKING_ANGLE = Angle.fromDegrees(125.0)
}

@Configurable
object SubsystemConfigurableTargets {
    // Intake Rollers Configurable RPM Targets //
    @JvmField
    var INTAKE_ROLLERS_CONFIGURABLE_RPM = 0.0

    // Intake Deploy Configurable Angle Targets //
    @JvmField
    var INTAKE_DEPLOY_CONFIGURABLE_DEGREES = 0.0

    // Shooter Configurable RPM Targets //
    @JvmField
    var FLYWHEEL_CONFIGURABLE_RPM = 1750.0

    // Hood Configurable Angle Targets //
    @JvmField
    var HOOD_CONFIGURABLE_DEGREES = 19.0

    // Turret Configurable Angle Targets //
    @JvmField
    var TURRET_CONFIGURABLE_DEGREES = 0.0

    // Indexer Configurable RPM Targets //
    @JvmField
    var INDEXER_CONFIGURABLE_RPM = 0.0

    // Flywheel Hard Stop Configurable Angle Targets //
    @JvmField
    var FLYWHEEL_HARD_STOP_CONFIGURABLE_ANGLE = 0.0
}
// TODO Tune new gains
@Configurable
object SubsystemControlGains {
    // Mecanum Angle PID Controller //
    @JvmField
    var MECANUM_ANGLE_PID = PIDCoefficients(0.6, 0.0, 0.03)

    @JvmField
    // 0.0001 Base FF
    var FLYWHEEL_MOTOR_FEEDFORWARD = SimpleMotorFeedforward(0.19878, 0.00032971, 0.0)
}