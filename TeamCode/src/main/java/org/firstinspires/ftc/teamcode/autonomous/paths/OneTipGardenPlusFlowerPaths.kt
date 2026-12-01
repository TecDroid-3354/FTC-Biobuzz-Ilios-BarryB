package org.firstinspires.ftc.teamcode.autonomous.paths

import com.pedropathing.api.Paths.*
import com.pedropathing.paths.Path
import com.pedropathing.paths.interpolator.Interpolator
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit
import org.firstinspires.ftc.teamcode.utils.Alliance
import org.firstinspires.ftc.teamcode.utils.autonomous.MirroredPoseFactory

class OneTipGardenPlusFlowerPaths(alliance: Alliance): MirroredPoseFactory(AngleUnit.DEGREES, alliance) {

    val start = poseFactory.of(58.0, 9.0, 180.0)
    private val point1 = poseFactory.of(14.5, 9.0, 180.0)
    private val point2 = poseFactory.of(27.6239, 9.0, 180.0)
    private val point3 = poseFactory.of(14.5, 10.5, 180.0)
    private val point3Control1 = poseFactory.of(21.6981, 11.6807, 0.0)
    private val point3Segment1Start = poseFactory.of(14.5, 10.5, 180.0)
    private val point3Segment1End = poseFactory.of(14.5, 10.5, 200.0)
    private val point3Segment2Start = poseFactory.of(14.5, 10.5, 200.0)
    private val point3Segment2End = poseFactory.of(14.5, 10.5, 180.0)
    private val point4 = poseFactory.of(60.0, 10.5, 180.0)
    private val point5Start = poseFactory.of(60.0, 10.5, 180.0)
    private val point5 = poseFactory.of(32.0494, 93.0231, 90.0)
    private val point5Control1 = poseFactory.of(25.3919, 5.4394, 0.0)
    private val point6 = poseFactory.of(46.7299, 126.69, 90.0)
    private val point7Start = poseFactory.of(46.7299, 126.69, 90.0)
    private val point7 = poseFactory.of(13.7569, 97.6088, 0.0)
    private val point7Control1 = poseFactory.of(43.1337, 97.472, 0.0)

    fun path1(): Path = line(start, point1).linear(start, point1)

    fun path2(): Path = line(point1, point2).reverseTangent()

    fun path3(): Path = curve(point2, point3Control1, point3).heading(Interpolator.piecewise().until(0.3, Interpolator.linear(point3Segment1Start, point3Segment1End)).until(1.0, Interpolator.linear(point3Segment2Start, point3Segment2End)))

    fun path4(): Path = line(point3, point4).constant(point4)

    fun path5(): Path = curve(point5Start, point5Control1, point5).linear(point5Start, point5)

    fun path6(): Path = line(point5, point6).constant(point6)

    fun path7(): Path = curve(point7Start, point7Control1, point7).linear(point7Start, point7)
}
