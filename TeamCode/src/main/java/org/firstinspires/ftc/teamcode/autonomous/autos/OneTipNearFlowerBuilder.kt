package org.firstinspires.ftc.teamcode.autonomous.autos

import com.pedropathing.math.Pose
import com.seattlesolvers.solverslib.command.CommandOpMode
import com.seattlesolvers.solverslib.command.SequentialCommandGroup
import com.seattlesolvers.solverslib.command.ParallelDeadlineGroup
import com.seattlesolvers.solverslib.command.InstantCommand
import com.seattlesolvers.solverslib.command.WaitCommand
import com.seattlesolvers.solverslib.gamepad.GamepadEx
import org.firstinspires.ftc.teamcode.Robot
import org.firstinspires.ftc.teamcode.autonomous.paths.OneTipNearFlowerPaths
import org.firstinspires.ftc.teamcode.utils.Alliance

/**
 * The following class was created with the objective of serving as a template for an autonomous routine.
 * This class is similar to the [org.firstinspires.ftc.teamcode.TeleOpMode], however, the [GamepadEx] and its command are inexistent here.
 * Declared below the [org.firstinspires.ftc.teamcode.Robot] is the [autonomousCommand] which is a [SequentialCommandGroup] and is the only command
 * that will be executed along the whole routine. You can nest inside the [autonomousCommand] several [org.firstinspires.ftc.teamcode.Robot.followPathCMD],
 * [SequentialCommandGroup], [ParallelDeadlineGroup], [InstantCommand], etc.
 * You'll need to create an instance of a org.firstinspires.ftc.teamcode.autonomous.paths.examplePaths.Paths class like [ExamplePaths] and initialize it with an [Alliance]. Once initialized
 * the [OneTipNearFlowerBuilder] can be initialized with both [Alliance.RED] or [Alliance.BLUE] and paths will be mirrored flawlessly.
 * Complete each [TODO] inside [OneTipNearFlowerBuilder] and the class will be ready to become the inheritor of an [com.qualcomm.robotcore.eventloop.opmode.Autonomous].
 */
open class OneTipNearFlowerBuilder(private val alliance: Alliance): CommandOpMode() {

    // The LogiTech controller
    private lateinit var controller: GamepadEx
    // Robot's declaration
    private lateinit var robot: Robot

    private lateinit var paths: OneTipNearFlowerPaths

    // Autonomous command declaration
    private lateinit var autonomousCommand: SequentialCommandGroup

    // Executed after the init button is pressed.
    override fun initialize() {
        super.reset()
        controller = GamepadEx(gamepad1)
        robot = Robot(alliance, hardwareMap, controller, telemetry)

        paths = OneTipNearFlowerPaths(alliance)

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
            robot.superstructure.setAutoScoringSequence(),
            robot.followPathCMD(paths.path5(), true, 1.0),
            ParallelDeadlineGroup(
                WaitCommand(3500),
                SequentialCommandGroup(
                    WaitCommand(500),
                        robot.followPathCMD(paths.path6(), true, 1.0
                    )
                ),
                robot.superstructure.setIntakeSequence()
            ).withTimeout(4000),
            robot.superstructure.setIntakeIdle().withTimeout(500),
            robot.followPathCMD(paths.path7(), true, 1.0),
            robot.followPathCMD(paths.path8(), true, 1.0)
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