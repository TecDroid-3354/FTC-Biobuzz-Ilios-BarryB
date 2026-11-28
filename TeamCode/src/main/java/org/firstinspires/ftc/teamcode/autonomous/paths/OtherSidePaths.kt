package org.firstinspires.ftc.teamcode.autonomous.paths

import com.pedropathing.paths.Path
import com.pedropathing.api.Paths
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit
import org.firstinspires.ftc.teamcode.utils.Alliance
import org.firstinspires.ftc.teamcode.utils.autonomous.MirroredPoseFactory

class OtherSidePaths(alliance: Alliance): MirroredPoseFactory(AngleUnit.DEGREES, alliance) {

    val start = poseFactory.of(62.6258, 131.939, 90.0)
    private val point1 = poseFactory.of(46.6551, 126.6983, 90.0)
    private val point1Control1 = poseFactory.of(53.7397, 93.6462, 0.0)
    private val point2 = poseFactory.of(9.608, 118.6809, 90.0)
    private val point2Control1 = poseFactory.of(40.394, 118.0565, 0.0)

    fun path1(): Path = Paths.curve(start, point1Control1, point1).constant(point1)

    fun path2(): Path = Paths.curve(point1, point2Control1, point2).constant(point2)

}
