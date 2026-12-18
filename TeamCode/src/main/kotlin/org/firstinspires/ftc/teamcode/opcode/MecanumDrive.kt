package org.firstinspires.ftc.teamcode.opcode

import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.Servo
import kotlin.math.round
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit
import org.firstinspires.ftc.teamcode.Robot

@TeleOp(name = "Mecanum Drive", group = "Robot")
class MecanumDrive : OpMode() {
    private companion object {
        const val LAUNCHER_POWER_STEP = 0.05
    }

    private lateinit var robot: Robot
    private lateinit var launcher: DcMotor
    private lateinit var servo: Servo

    private var launcherPower = 0.0
    private var dpadUpWasPressed = false
    private var dpadDownWasPressed = false

    override fun init() {
        robot = Robot(hardwareMap)
        launcher = robot.motor("launcher")
        servo = robot.servo("tomServo", initialPosition = 0.0)
    }

    override fun loop() {
        updateLauncherPower()

        robot.odometry.update()
        robot.drive(
                -gamepad1.left_stick_y.toDouble(),
                gamepad1.left_stick_x.toDouble(),
                gamepad1.right_stick_x.toDouble()
        )
        launcher.power = launcherPower

        telemetry.addData("Launcher power", "%.2f", launcherPower)
        telemetry.addData("Servo position", "%.2f", servo.position)
        telemetry.addData("Odometry status", robot.odometry.deviceStatus)
        telemetry.addData("X position", "%.2f m", robot.odometry.x(DistanceUnit.METER))
        telemetry.addData("Y position", "%.2f m", robot.odometry.y(DistanceUnit.METER))
        telemetry.addData("Heading", "%.2f deg", robot.odometry.heading(AngleUnit.DEGREES))
        telemetry.update()
    }

    override fun stop() {
        robot.stopAll()
    }

    private fun updateLauncherPower() {
        val dpadUpPressed = gamepad1.dpad_up
        val dpadDownPressed = gamepad1.dpad_down

        var delta = 0.0
        if (dpadUpPressed && !dpadUpWasPressed) {
            delta += LAUNCHER_POWER_STEP
            servo.position = 1.0
        }

        if (dpadDownPressed && !dpadDownWasPressed) {
            delta -= LAUNCHER_POWER_STEP
            servo.position = 0.0
        }

        dpadUpWasPressed = dpadUpPressed
        dpadDownWasPressed = dpadDownPressed

        if (delta != 0.0) {
            launcherPower = (round((launcherPower + delta) * 20.0) / 20.0).coerceIn(-1.0, 1.0)
        }
    }
}
