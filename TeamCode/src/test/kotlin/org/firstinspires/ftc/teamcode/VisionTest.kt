package org.firstinspires.ftc.teamcode

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver
import com.qualcomm.hardware.limelightvision.Limelight3A
import com.qualcomm.robotcore.hardware.HardwareDevice
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.hardware.I2cDeviceSynchSimple
import org.firstinspires.ftc.robotcore.external.Telemetry
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit
import java.lang.reflect.Proxy
import java.net.InetAddress
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertNull
import kotlin.test.assertTrue

class VisionTest {
    @Test
    fun missingLimelightNoOpsSafely() {
        val hardwareMap = testHardwareMap(includeLimelight = false)
        val robot = Robot(hardwareMap)

        assertFalse(robot.vision.isAvailable)

        robot.vision.start(pipeline = 1)
        assertNull(robot.vision.latestAprilTag())

        val lines = mutableListOf<String>()
        val telemetry = fakeTelemetry(lines)
        robot.vision.followAprilTag(robot, telemetry)

        assertEquals(listOf("No AprilTag target"), lines)
        robot.vision.stop()
    }

    @Test
    fun presentLimelightMarksVisionAvailable() {
        val hardwareMap = testHardwareMap(includeLimelight = true)
        val robot = Robot(hardwareMap)

        assertTrue(robot.vision.isAvailable)
    }

    private class FakeHardwareMap : HardwareMap(null, null) {
        private val devices = mutableMapOf<String, HardwareDevice>()

        fun register(deviceName: String, device: HardwareDevice) {
            devices[deviceName] = device
        }

        override fun <T> tryGet(classOrInterface: Class<out T>, deviceName: String): T? {
            val device = devices[deviceName] ?: return null
            return if (classOrInterface.isInstance(device)) classOrInterface.cast(device) else null
        }
    }

    private fun testHardwareMap(includeLimelight: Boolean): FakeHardwareMap {
        return FakeHardwareMap().apply {
            register("odo", fakePinpoint())
            if (includeLimelight) {
                register("limelight", Limelight3A(null, "limelight", InetAddress.getLoopbackAddress()))
            }
        }
    }

    private fun fakePinpoint(): GoBildaPinpointDriver {
        val fakeI2c = Proxy.newProxyInstance(
            I2cDeviceSynchSimple::class.java.classLoader,
            arrayOf(I2cDeviceSynchSimple::class.java)
        ) { _, method, _ ->
            when (method.returnType) {
                Boolean::class.javaPrimitiveType -> false
                Int::class.javaPrimitiveType -> 0
                Double::class.javaPrimitiveType -> 0.0
                ByteArray::class.java -> ByteArray(0)
                HardwareDevice.Manufacturer::class.java -> HardwareDevice.Manufacturer.Unknown
                else -> null
            }
        } as I2cDeviceSynchSimple

        return object : GoBildaPinpointDriver(fakeI2c, false) {
            override fun initializeIfNecessary() {}
            override fun doInitialize(): Boolean = true
            override fun setEncoderDirections(xEncoder: EncoderDirection?, yEncoder: EncoderDirection?) {}
            override fun setEncoderResolution(pods: GoBildaOdometryPods?) {}
            override fun setOffsets(xOffset: Double, yOffset: Double, distanceUnit: DistanceUnit?) {}
        }
    }

    private fun fakeTelemetry(lines: MutableList<String>): Telemetry {
        return Proxy.newProxyInstance(
            Telemetry::class.java.classLoader,
            arrayOf(Telemetry::class.java)
        ) { _, method, args ->
            when (method.name) {
                "addLine" -> {
                    if (args != null && args.isNotEmpty()) {
                        lines += args[0].toString()
                    }
                    null
                }
                else -> when (method.returnType) {
                    Boolean::class.javaPrimitiveType -> false
                    Int::class.javaPrimitiveType -> 0
                    Double::class.javaPrimitiveType -> 0.0
                    else -> null
                }
            }
        } as Telemetry
    }
}
