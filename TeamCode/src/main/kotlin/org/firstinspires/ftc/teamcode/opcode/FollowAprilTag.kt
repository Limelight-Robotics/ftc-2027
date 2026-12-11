package org.firstinspires.ftc.teamcode.opcode

import androidx.compose.remote.creation.dsl.sign
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import org.firstinspires.ftc.teamcode.Robot
import java.lang.Double.max
import java.lang.Double.min

@Autonomous(name = "Follow AprilTag", group = "Robot")
class FollowAprilTag : LinearOpMode() {
    private val targetDistanceMeters = 1.25
    private val targetTagId = -1
    private val forwardGain = 0.80
    private val strafeGain = 0.25
    private val rotateGain = 1.0
    private val drivePowerMultiplier = 0.25 // 25% speed

    override fun runOpMode() {
        val robot = Robot(hardwareMap)

        telemetry.setMsTransmissionInterval(50)
        robot.vision.start()
        telemetry.addLine("Limelight ready; point it at an AprilTag")
        telemetry.update()
        waitForStart()

        try {
            while (opModeIsActive()) {
                val target = robot.vision.latestAprilTag(targetTagId)
                if (target == null) {
                    robot.stopDriveTrain()
                    telemetry.addLine("No AprilTag target")
                } else {
                    val forwardError = target.horizontalDistanceMeters - targetDistanceMeters
                    val forwardPower = chasePower(forwardError, forwardGain, 0.65)
                    val rightPower = clipped(target.xMeters * strafeGain, 0.30) * drivePowerMultiplier
                    val rotatePower = clipped(target.bearingRadians * rotateGain, 0.45) * drivePowerMultiplier

                    robot.drive(forwardPower, rightPower, rotatePower)
                    updateTelemetry(
                        horizontalDistance = target.horizontalDistanceMeters,
                        forwardError = forwardError,
                        positionX = target.xMeters,
                        positionZ = target.zMeters,
                        bearingRadians = target.bearingRadians,
                        rotatePower = rotatePower,
                        tagId = target.id
                    )
                }
                telemetry.update()
                idle()
            }
        } finally {
            robot.stopDriveTrain()
            robot.vision.stop()
        }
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

    private fun updateTelemetry(
        horizontalDistance: Double,
        forwardError: Double,
        positionX: Double,
        positionZ: Double,
        bearingRadians: Double,
        rotatePower: Double,
        tagId: Int
    ) {
        telemetry.addData("Tag distance", "%.2f m", horizontalDistance)
        telemetry.addData("Distance error", "%.2f m", forwardError)
        telemetry.addData("Lateral error", "%.2f m", positionX)
        telemetry.addData("Forward depth", "%.2f m", positionZ)
        telemetry.addData("Bearing", "%.1f deg", bearingRadians * 180.0 / PI)
        telemetry.addData("Rotate power", "%.2f", rotatePower)
        telemetry.addData("Tag", tagId)
    }
}