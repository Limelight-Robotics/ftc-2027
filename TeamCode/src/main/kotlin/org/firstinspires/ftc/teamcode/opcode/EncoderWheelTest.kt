package org.firstinspires.ftc.teamcode.opcode

import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit
import org.firstinspires.ftc.teamcode.Robot

@TeleOp(name = "Encoder Wheel Test", group = "Testing")
class EncoderWheelTest : OpMode() {
    private lateinit var robot: Robot
    private var resetButtonWasPressed = false

    fun resetOdometry() {
        robot.odometry.reset()

        telemetry.addLine("Odometry computer reset")
        telemetry.update()
    }

    override fun init() {
        robot = Robot(hardwareMap)
        resetOdometry()
    }

    override fun loop() {
        if (gamepad1.a && !resetButtonWasPressed) {
            resetOdometry()
        }
        resetButtonWasPressed = gamepad1.a

        robot.odometry.update()
        updateTelemetry()
    }

    fun updateTelemetry() {
        telemetry.addData("Device status", robot.odometry.deviceStatus)
        telemetry.addData("X position", "%.2f m", robot.odometry.x(DistanceUnit.METER))
        telemetry.addData("Y position", "%.2f m", robot.odometry.y(DistanceUnit.METER))
        telemetry.addData("Heading", "%.2f deg", robot.odometry.heading(AngleUnit.DEGREES))
        telemetry.update()
    }
}