package org.firstinspires.ftc.teamcode.opModes.autonomous

import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import org.firstinspires.ftc.teamcode.autonomous.autos.FlowerBuilder
import org.firstinspires.ftc.teamcode.autonomous.autos.OneTipGardenPlusFlowerBuilder
import org.firstinspires.ftc.teamcode.autonomous.autos.TwoTipParkBuilder
import org.firstinspires.ftc.teamcode.utils.Alliance

@Autonomous(group = "Autonomous", name = "Flower - Red")
class FlowerAutonomousRed: FlowerBuilder(Alliance.RED)

@Autonomous(group = "Autonomous", name = "Flower - Blue")
class FlowerAutonomousBlue: FlowerBuilder(Alliance.BLUE)

@Autonomous(group = "Autonomous", name = "One Tip Secured - Blue")
class OneTipSafeAutonomousBlue: OneTipGardenPlusFlowerBuilder(Alliance.BLUE)

@Autonomous(group = "Autonomous", name = "One Tip Secured - Red")
class OneTipSafeAutonomousRed: OneTipGardenPlusFlowerBuilder(Alliance.RED)

@Autonomous(group = "Autonomous", name = "Two Tip - Blue")
class TwoTipAutonomousBlue(): TwoTipParkBuilder(Alliance.BLUE)

@Autonomous(group = "Autonomous", name = "Two Tip - Red")
class TwoTipAutonomousRed(): TwoTipParkBuilder(Alliance.RED)