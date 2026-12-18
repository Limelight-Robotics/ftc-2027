package org.firstinspires.ftc.teamcode

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver
import com.qualcomm.robotcore.hardware.HardwareMap
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit

class Odometry(hardwareMap: HardwareMap) {
    private val pinpoint = hardwareMap.get(GoBildaPinpointDriver::class.java, "odo")

    val deviceStatus: GoBildaPinpointDriver.DeviceStatus?
        get() = pinpoint.deviceStatus

    init {
        pinpoint.setEncoderDirections(
            GoBildaPinpointDriver.EncoderDirection.FORWARD,
            GoBildaPinpointDriver.EncoderDirection.REVERSED
        )
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_SWINGARM_POD)
        pinpoint.setOffsets(119.8563, 203.2000, DistanceUnit.MM)
    }

    fun update() {
        pinpoint.update()
    }

    fun reset() {
        pinpoint.resetPosAndIMU()
        update()
    }

    fun x(unit: DistanceUnit = DistanceUnit.METER): Double {
        return pinpoint.getPosX(unit)
    }

    fun y(unit: DistanceUnit = DistanceUnit.METER): Double {
        return pinpoint.getPosY(unit)
    }

    fun heading(unit: AngleUnit = AngleUnit.RADIANS): Double {
        return pinpoint.getHeading(unit)
    }
}
