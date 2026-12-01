package org.firstinspires.ftc.teamcode.autonomous.autos

import com.seattlesolvers.solverslib.command.CommandOpMode
import com.seattlesolvers.solverslib.command.SequentialCommandGroup
import com.seattlesolvers.solverslib.command.ParallelDeadlineGroup
import com.seattlesolvers.solverslib.command.InstantCommand
import com.seattlesolvers.solverslib.command.WaitCommand
import com.seattlesolvers.solverslib.gamepad.GamepadEx
import org.firstinspires.ftc.teamcode.Robot
import org.firstinspires.ftc.teamcode.autonomous.paths.FlowerPaths
import org.firstinspires.ftc.teamcode.utils.Alliance

/**
 * The following class was created with the objective of serving as a template for an autonomous routine.
 * This class is similar to the [org.firstinspires.ftc.teamcode.TeleOpMode], however, the [GamepadEx] and its command are inexistent here.
 * Declared below the [org.firstinspires.ftc.teamcode.Robot] is the [autonomousCommand] which is a [SequentialCommandGroup] and is the only command
 * that will be executed along the whole routine. You can nest inside the [autonomousCommand] several [org.firstinspires.ftc.teamcode.Robot.followPathCMD],
 * [SequentialCommandGroup], [ParallelDeadlineGroup], [InstantCommand], etc.
 * You'll need to create an instance of a org.firstinspires.ftc.teamcode.autonomous.paths.examplePaths.Paths class like [ExamplePaths] and initialize it with an [Alliance]. Once initialized
 * the [FlowerBuilder] can be initialized with both [Alliance.RED] or [Alliance.BLUE] and paths will be mirrored flawlessly.
 * Complete each [TODO] inside [FlowerBuilder] and the class will be ready to become the inheritor of an [com.qualcomm.robotcore.eventloop.opmode.Autonomous].
 */
open class FlowerBuilder(private val alliance: Alliance): CommandOpMode() {

    // The LogiTech controller
    private lateinit var controller: GamepadEx
    // Robot's declaration
    private lateinit var robot: Robot
    private lateinit var paths: FlowerPaths

    // Autonomous command declaration
    private lateinit var autonomousCommand: SequentialCommandGroup

    // Executed after the init button is pressed.
    override fun initialize() {
        super.reset()
        controller = GamepadEx(gamepad1)
        robot = Robot(alliance, hardwareMap, controller, telemetry)

        paths = FlowerPaths(alliance)

        robot.initAuto(paths.start)

        // Chain commands inside the autonomous command //
        autonomousCommand = SequentialCommandGroup(
            WaitCommand(15000),
            robot.superstructure.setAutoScoringSequence(),
            ParallelDeadlineGroup(
                WaitCommand(2250),
                robot.followPathCMD(paths.path1(), true, 1.0),
                SequentialCommandGroup(
                    WaitCommand(500),
                    robot.superstructure.toggleAndIntakeSequence()
                )
            ),
            robot.superstructure.stopIntakeRollers(),
            robot.superstructure.setAutoScoringSequence(),
            robot.followPathCMD(paths.path2(), true, 1.0)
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