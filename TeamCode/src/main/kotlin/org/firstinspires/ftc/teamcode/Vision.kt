package org.firstinspires.ftc.teamcode

import com.qualcomm.hardware.limelightvision.Limelight3A
import com.qualcomm.robotcore.hardware.HardwareMap
import org.firstinspires.ftc.robotcore.external.Telemetry
import kotlin.math.atan2
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sign
import kotlin.math.PI

data class AprilTagTarget(
    val id: Int,
    val xMeters: Double,
    val zMeters: Double
) {
    val horizontalDistanceMeters = hypot(xMeters, zMeters)
    val bearingRadians = atan2(xMeters, zMeters)
}

class Vision(hardwareMap: HardwareMap) {
    private val targetDistanceMeters = 1.25
    private val forwardGain = 0.80
    private val strafeGain = 0.25
    private val rotateGain = 1.0
    private val drivePowerMultiplier = 0.25

    private val limelight: Limelight3A? = hardwareMap.tryGet(Limelight3A::class.java, "limelight")

    val isAvailable: Boolean
        get() = limelight != null

    fun start(pipeline: Int = 0) {
        val device = limelight ?: return
        device.pipelineSwitch(pipeline)
        device.start()
    }

    fun stop() {
        limelight?.stop()
    }

    fun latestAprilTag(tagId: Int = -1): AprilTagTarget? {
        val result = limelight?.latestResult ?: return null
        if (!result.isValid) return null

        val fiducial = result.fiducialResults
            .firstOrNull { tagId < 0 || it.fiducialId == tagId }
            ?: return null
        val position = fiducial.targetPoseRobotSpace.position
        return AprilTagTarget(fiducial.fiducialId, position.x, position.z)
    }

    fun followAprilTag(robot: Robot, telemetry: Telemetry, tagId: Int = -1) {
        val target = latestAprilTag(tagId)
        if (target == null) {
            robot.stopDriveTrain()
            telemetry.addLine("No AprilTag target")
            return
        }

        val forwardError = target.horizontalDistanceMeters - targetDistanceMeters
        val forwardPower = chasePower(forwardError, forwardGain, 0.65)
        val rightPower = clipped(target.xMeters * strafeGain, 0.30) * drivePowerMultiplier
        val rotatePower = clipped(target.bearingRadians * rotateGain, 0.45) * drivePowerMultiplier

        robot.drive(forwardPower, rightPower, rotatePower)
        telemetry.addData("Tag distance", "%.2f m", target.horizontalDistanceMeters)
        telemetry.addData("Distance error", "%.2f m", forwardError)
        telemetry.addData("Lateral error", "%.2f m", target.xMeters)
        telemetry.addData("Forward depth", "%.2f m", target.zMeters)
        telemetry.addData("Bearing", "%.1f deg", target.bearingRadians * 180.0 / PI)
        telemetry.addData("Rotate power", "%.2f", rotatePower)
        telemetry.addData("Tag", target.id)
    }

    private fun clipped(value: Double, limit: Double): Double {
        return max(-limit, min(limit, value))
    }

    private fun chasePower(error: Double, gain: Double, limit: Double): Double {
        if (kotlin.math.abs(error) < 0.10) return 0.0
        val proportionalPower = clipped(error * gain, limit)
        val minimumPower = 0.15 * sign(error)
        val power = if (kotlin.math.abs(proportionalPower) < kotlin.math.abs(minimumPower)) {
            minimumPower
        } else {
            proportionalPower
        }
        return power * drivePowerMultiplier
    }
}
