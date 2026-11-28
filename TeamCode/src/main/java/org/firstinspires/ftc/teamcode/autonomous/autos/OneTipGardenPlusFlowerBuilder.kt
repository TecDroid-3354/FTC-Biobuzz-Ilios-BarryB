package org.firstinspires.ftc.teamcode.autonomous.autos

import com.seattlesolvers.solverslib.command.CommandOpMode
import com.seattlesolvers.solverslib.command.ParallelCommandGroup
import com.seattlesolvers.solverslib.command.SequentialCommandGroup
import com.seattlesolvers.solverslib.command.ParallelDeadlineGroup
import com.seattlesolvers.solverslib.command.WaitCommand
import com.seattlesolvers.solverslib.gamepad.GamepadEx
import org.firstinspires.ftc.teamcode.Robot
import org.firstinspires.ftc.teamcode.autonomous.paths.OneTipGardenPlusFlowerPaths
import org.firstinspires.ftc.teamcode.utils.Alliance

open class OneTipGardenPlusFlowerBuilder(private val alliance: Alliance): CommandOpMode() {

    // The LogiTech controller
    private lateinit var controller: GamepadEx
    // Robot's declaration
    private lateinit var robot: Robot

    private lateinit var paths: OneTipGardenPlusFlowerPaths
    // Autonomous command declaration
    private lateinit var autonomousCommand: SequentialCommandGroup

    // Executed after the init button is pressed.
    override fun initialize() {
        super.reset()
        controller = GamepadEx(gamepad1)
        robot = Robot(alliance, hardwareMap, controller, telemetry)

        paths = OneTipGardenPlusFlowerPaths(alliance)

        robot.initAuto(paths.start)

        // Chain commands inside the autonomous command //
        autonomousCommand = SequentialCommandGroup(
            robot.superstructure.setAutoScoringSequence(),
            ParallelDeadlineGroup(
                SequentialCommandGroup(
                    robot.followPathCMD(paths.path1(), true, 0.35),
                    robot.followPathCMD(paths.path2(), true, 0.8),
                    robot.followPathCMD(paths.path3(), true, 0.8)
                ),
                robot.superstructure.toggleAndIntakeSequence()
            ),
            robot.superstructure.setIntakeIdle().withTimeout(1000),
            robot.followPathCMD(paths.path4(), true, 1.0),
            robot.superstructure.setPresetScoringSequence(),
            robot.followPathCMD(paths.path5(), false, 1.0),
            robot.followPathCMD(paths.path6(), true, 1.0),
            ParallelDeadlineGroup(
                WaitCommand(2000),
                robot.followPathCMD(paths.path7(), true, 1.0),
                robot.superstructure.setIntakeSequence()
            ),
            robot.superstructure.setAutoScoringSequence(),
            robot.followPathCMD(paths.path8(), true, 1.0)
            // double safety
        )
    }

    // Executed indefinitely after the init button is pressed
    override fun initialize_loop() {
        robot.initLoop()
    }

    override fun preRun() {
        // Schedule autonomous command
        autonomousCommand.schedule()
    }

    // Executed after the play button is pressed
    override fun run() {
        robot.run()
        robot.onEnd()
        robot.printTelemetry(robot.pTelemetry)
    }

    // Executed when the OpMode ends
    override fun end() {
        robot.onEnd()
    }
}