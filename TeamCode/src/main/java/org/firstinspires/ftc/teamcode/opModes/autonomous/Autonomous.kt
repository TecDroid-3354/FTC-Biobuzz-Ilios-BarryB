package org.firstinspires.ftc.teamcode.opModes.autonomous

import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import org.firstinspires.ftc.teamcode.autonomous.autos.OneTipNearFlowerBuilder
import org.firstinspires.ftc.teamcode.autonomous.autos.TwoTipParkBuilder
import org.firstinspires.ftc.teamcode.utils.Alliance

@Autonomous(group = "Autonomous", name = "One Tip Secured - Blue", preselectTeleOp = Alliance.BLUE_TELEOP_NAME)
class OneTipSafeAutonomousBlue: OneTipNearFlowerBuilder(Alliance.BLUE)

@Autonomous(group = "Autonomous", name = "One Tip Secured - Red", preselectTeleOp = Alliance.RED_TELEOP_NAME)
class OneTipSafeAutonomousRed: OneTipNearFlowerBuilder(Alliance.RED)

@Autonomous(group = "Autonomous", name = "Two Tip - Blue", preselectTeleOp = Alliance.BLUE_TELEOP_NAME)
class TwoTipAutonomousBlue: TwoTipParkBuilder(Alliance.BLUE)

@Autonomous(group = "Autonomous", name = "Two Tip - Red", preselectTeleOp = Alliance.RED_TELEOP_NAME)
class TwoTipAutonomousRed: TwoTipParkBuilder(Alliance.RED)