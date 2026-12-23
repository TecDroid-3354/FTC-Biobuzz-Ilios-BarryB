package org.firstinspires.ftc.teamcode

import com.bylazar.gamepad.PanelsGamepad
import com.bylazar.telemetry.TelemetryManager
import com.pedropathing.math.Pose
import com.pedropathing.paths.Path
import com.qualcomm.robotcore.hardware.Gamepad
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.hardware.VoltageSensor
import com.seattlesolvers.solverslib.command.Command
import com.seattlesolvers.solverslib.command.InstantCommand
import com.seattlesolvers.solverslib.command.button.Trigger
import com.seattlesolvers.solverslib.controller.wpilibcontroller.SimpleMotorFeedforward
import com.seattlesolvers.solverslib.gamepad.GamepadEx
import org.firstinspires.ftc.robotcore.external.Telemetry
import org.firstinspires.ftc.teamcode.constants.SubsystemControlGains
import org.firstinspires.ftc.teamcode.constants.panelsMode
import org.firstinspires.ftc.teamcode.systems.Superstructure
import org.firstinspires.ftc.teamcode.utils.Alliance
import org.firstinspires.ftc.teamcode.utils.TecDroidRobot
import org.firstinspires.ftc.teamcode.utils.autonomous.PoseStorage
import org.firstinspires.ftc.teamcode.utils.devices.sensors.CachedVoltageSensor
import org.firstinspires.ftc.teamcode.utils.extensions.circle
import org.firstinspires.ftc.teamcode.utils.extensions.cross
import org.firstinspires.ftc.teamcode.utils.extensions.dpadDown
import org.firstinspires.ftc.teamcode.utils.extensions.dpadLeft
import org.firstinspires.ftc.teamcode.utils.extensions.dpadRight
import org.firstinspires.ftc.teamcode.utils.extensions.dpadUp
import org.firstinspires.ftc.teamcode.utils.extensions.leftBumper
import org.firstinspires.ftc.teamcode.utils.extensions.leftTrigger
import org.firstinspires.ftc.teamcode.utils.extensions.onFalse
import org.firstinspires.ftc.teamcode.utils.extensions.onTrue
import org.firstinspires.ftc.teamcode.utils.extensions.rightBumper
import org.firstinspires.ftc.teamcode.utils.extensions.rightTrigger
import org.firstinspires.ftc.teamcode.utils.extensions.start
import org.firstinspires.ftc.teamcode.utils.extensions.triangle
import org.firstinspires.ftc.teamcode.utils.extensions.whileTrue
import org.firstinspires.ftc.teamcode.utils.extensions.y
import org.firstinspires.ftc.teamcode.utils.units.Voltage

class Robot(
    alliance: Alliance,
    hardwareMap: HardwareMap,
    private val gamepad1: Gamepad,
    private val telemetry: Telemetry
): TecDroidRobot(hardwareMap) {

    /* Superstructure Declaration */
    var superstructure: Superstructure

    private var controller: GamepadEx

    private var panelsGamePad = PanelsGamepad.firstManager

    private val batterySensor: CachedVoltageSensor = CachedVoltageSensor(hardwareMap)

    init {
        controller = GamepadEx(gamepad1)
        superstructure = Superstructure(hardwareMap, controller, alliance, pTelemetry, batterySensor)
    }

    override fun preAuto(command: Command) {
        superstructure.preAuto(command).run()
    }

    /**
     * Runs once when init is pressed during auto.
     * Initialize auto commands and set STARTING pose.
     */
    override fun initAuto(startingPose: Pose) {
        //superstructure.setTurretDefaultCommand()
        superstructure.setPose(startingPose)
    }

    /* Runs indefinitely after the init button on the DS is pressed. Stops when play button is pressed */
    override fun initLoop() {}

    /**
     * Runs once before the main loop of the robot [loop]
     */
    override fun preTeleOp() {}

    /* Initialize your teleop controller commands here */
    // Robot.kt
    override fun initTeleOp(autoEndPose: Pose) {
        superstructure.setPose(autoEndPose)
        superstructure.setDriveDefaultCommand(
            { if (panelsMode) -panelsGamePad.leftStickY else controller.leftY },
            { if (panelsMode) panelsGamePad.leftStickX else controller.leftX },
            { if (panelsMode) panelsGamePad.rightStickX else controller.rightX },
        )
        //superstructure.setTurretDefaultCommand()

        // Configure Control Bindings
        configureBindings()
    }

    /**
     * Runs periodically, useful for updating variables or configurables.
     */
    override fun loop() {
        if (panelsMode) {
            panelsGamePad.asCombinedFTCGamepad(gamepad1)

            if (panelsGamePad.options) {
                superstructure.resetAllianceAccordingPose().schedule()
            }

            if (panelsGamePad.triangle) {
                superstructure.toggleDropDownBehavior().schedule()
            }

            if (panelsGamePad.dpadUp) {
                superstructure.toggleFlywheelEnabled().schedule()
            }
        }
    }

    /**
     * Runs once on the end of OpModes.
     */
    override fun onEnd() {
        superstructure.onEnd().run()
    }

    /**
     * Runs inside the main loop of the robot. Print telemetry ONLY.
     */
    override fun printTelemetry(telemetryManager: TelemetryManager) {
        // Add here your telemetry. telemetryManager.addData("Name", variable)
        //superstructure.logFlywheel()
        //superstructure.logTurret()
        superstructure.logOdometry()
        telemetryManager.update()
    }

    /* Common method to follow any path */
    override fun followPathCMD(path: Path, holdEnd: Boolean, maxPower: Double): Command {
        return superstructure.followPathCommand(path, holdEnd, maxPower)
    }

    /**
     * Write here your controller.button() commands.
     */
    override fun configureBindings() {

        if (panelsMode) {
//            Trigger { panelsGamePad.r1 }
//                .whileTrue(superstructure.setIntakeSequence())
//                .onFalse(superstructure.setIntakeIdle())
//
//            Trigger { panelsGamePad.r2 > 0.5 }
//                .onTrue(superstructure.setScoringSequence())
//                .onFalse(superstructure.stopShootingSequence())
//
//            Trigger { panelsGamePad.l2 > 0.5 }
//                .onTrue(superstructure.setPresetScoringSequence())
//                .onFalse(superstructure.stopShootingSequence())
//
//            Trigger { panelsGamePad.circle }
//                .onTrue(superstructure.setTurretConfigurableAngle())
        } else {
//            controller.start()
//                .onTrue(superstructure.resetAllianceAccordingPose())
//
//            controller.dpadRight()
//                .whileTrue(superstructure.driveToRightPark())
//
//            controller.dpadLeft()
//                .whileTrue(superstructure.driveToLeftPark())
//
//            controller.dpadUp()
//                .onTrue(superstructure.toggleFlywheelEnabled())
//
//            controller.triangle()
//                .onTrue(superstructure.toggleDropDownBehavior())
//
//            controller.rightBumper()
//                .whileTrue(superstructure.setIntakeSequence())
//                .onFalse(superstructure.setIntakeIdle())
//
//            controller.rightTrigger()
//                .onTrue(superstructure.setScoringSequence())//.alongWith(superstructure.setControllerRumbleRepeated()))
//                .onFalse(superstructure.stopShootingSequence())//.alongWith(superstructure.stopControllerRumble()))
//
//            controller.leftTrigger()
//                .onTrue(superstructure.setPresetScoringSequence())//.alongWith(superstructure.setControllerRumbleRepeated()))
//                .onFalse(superstructure.stopShootingSequence())
        }
    }
}