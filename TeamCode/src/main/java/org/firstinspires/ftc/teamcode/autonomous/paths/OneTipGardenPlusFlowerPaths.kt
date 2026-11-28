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
    private val point4 = poseFactory.of(58.0849, 10.5, 180.0)
    private val point5Start = poseFactory.of(58.0849, 10.5, 180.0)
    private val point5 = poseFactory.of(58.0, 39.7423, 90.0)
    private val point6 = poseFactory.of(58.0, 108.4178, 90.0)
    private val point7 = poseFactory.of(46.7299, 124.686, 90.0)
    private val point7Control1 = poseFactory.of(48.2666, 114.9827, 0.0)
    private val point8Start = poseFactory.of(46.7299, 124.686, 90.0)
    private val point8 = poseFactory.of(13.7569, 97.6088, 0.0)
    private val point8Control1 = poseFactory.of(43.1337, 97.472, 0.0)

    fun path1(): Path = line(start, point1).linear(start, point1)

    fun path2(): Path = line(point1, point2).reverseTangent()

    fun path3(): Path = curve(point2, point3Control1, point3).heading(Interpolator.piecewise().until(0.3, Interpolator.linear(point3Segment1Start, point3Segment1End)).until(1.0, Interpolator.linear(point3Segment2Start, point3Segment2End)))

    fun path4(): Path = line(point3, point4).constant(point4)

    fun path5(): Path = line(point5Start, point5).linear(point5Start, point5)

    fun path6(): Path = line(point5, point6).tangent()

    fun path7(): Path = curve(point6, point7Control1, point7).constant(point7)

    fun path8(): Path = curve(point8Start, point8Control1, point8).linear(point8Start, point8)
}
