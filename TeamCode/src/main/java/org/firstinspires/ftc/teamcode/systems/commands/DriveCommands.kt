package org.firstinspires.ftc.teamcode.systems.commands

import com.seattlesolvers.solverslib.command.CommandBase
import org.firstinspires.ftc.teamcode.subsystems.mecanum.Mecanum
import java.util.function.DoubleSupplier

class DriveFollowingDriverInput(
    private var mecanum: Mecanum,
    private var leftY: DoubleSupplier,
    private var leftX: DoubleSupplier,
    private var rightX: DoubleSupplier
): CommandBase() {

    init {
        addRequirements(mecanum)
    }

    override fun execute() {
        mecanum.driveFollowingDriverInput(leftY.asDouble, leftX.asDouble, rightX.asDouble)
    }

    override fun end(interrupted: Boolean) {
        mecanum.driveFollowingDriverInput(0.0, 0.0, 0.0)
    }

    override fun isFinished(): Boolean = false
}