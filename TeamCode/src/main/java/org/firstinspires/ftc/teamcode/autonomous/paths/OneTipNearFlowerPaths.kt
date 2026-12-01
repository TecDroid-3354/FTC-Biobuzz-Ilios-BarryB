package org.firstinspires.ftc.teamcode.autonomous.paths

import com.pedropathing.api.Paths.*
import com.pedropathing.paths.Path
import com.pedropathing.paths.interpolator.Interpolator
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit
import org.firstinspires.ftc.teamcode.utils.Alliance
import org.firstinspires.ftc.teamcode.utils.autonomous.MirroredPoseFactory

class OneTipNearFlowerPaths(alliance: Alliance): MirroredPoseFactory(AngleUnit.DEGREES, alliance) {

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
    private val point5 = poseFactory.of(22.6597, 46.0748, 180.0)
    private val point5Control1 = poseFactory.of(28.5243, 26.7614, 0.0)
    private val point6 = poseFactory.of(15.0, 46.07, -179.9597)
    private val point7 = poseFactory.of(22.66, 46.07, 180.0)
    private val point8Start = poseFactory.of(22.66, 46.07, 180.0)
    private val point8 = poseFactory.of(11.5733, 93.3507, -90.0)

    fun path1(): Path = line(start, point1).linear(start, point1)

    fun path2(): Path = line(point1, point2).reverseTangent()

    fun path3(): Path = curve(point2, point3Control1, point3).heading(Interpolator.piecewise().until(0.3, Interpolator.linear(point3Segment1Start, point3Segment1End)).until(1.0, Interpolator.linear(point3Segment2Start, point3Segment2End)))

    fun path4(): Path = line(point3, point4).constant(point4)

    fun path5(): Path = curve(point5Start, point5Control1, point5).linear(point5Start, point5)

    fun path6(): Path = line(point5, point6).tangent()

    fun path7(): Path = line(point6, point7).constant(point7)

    fun path8(): Path = line(point8Start, point8).linear(point8Start, point8)
}
