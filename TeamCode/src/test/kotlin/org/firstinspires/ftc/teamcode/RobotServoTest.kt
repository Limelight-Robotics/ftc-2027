package org.firstinspires.ftc.teamcode

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver
import com.qualcomm.hardware.limelightvision.Limelight3A
import com.qualcomm.robotcore.hardware.HardwareDevice
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.hardware.I2cDeviceSynchSimple
import com.qualcomm.robotcore.hardware.Servo
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit
import java.lang.reflect.Proxy
import java.net.InetAddress
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertFailsWith
import kotlin.test.assertFalse
import kotlin.test.assertSame
import kotlin.test.assertTrue

class RobotServoTest {
    @Test
    fun registersAndConfiguresExistingServo() {
        val realServo = fakeServo()
        val hardwareMap = testHardwareMap {
            register("tomServo", realServo.servo)
        }

        val robot = Robot(hardwareMap)
        val servo = robot.servo(
            name = "launcherGate",
            deviceName = "tomServo",
            reverse = true,
            initialPosition = 0.25,
            minPosition = 0.1,
            maxPosition = 0.9
        ) {
            position = 0.4
        }

        assertSame(realServo.servo, servo)
        assertSame(realServo.servo, robot.servos["launcherGate"])
        assertEquals(Servo.Direction.REVERSE, servo.direction)
        assertEquals(0.1 to 0.9, realServo.scaledRange)
        assertEquals(0.4, servo.position, 1e-9)

        // Subsequent lookup returns cached instance without reapplying config
        val secondLookup = robot.servo("launcherGate", reverse = false, initialPosition = 0.0)
        assertSame(servo, secondLookup)
        assertEquals(Servo.Direction.REVERSE, secondLookup.direction)
        assertEquals(0.4, secondLookup.position, 1e-9)
    }

    @Test
    fun missingServoReturnsCachedNoOpServoWithoutRegisteringInServosMap() {
        val robot = Robot(testHardwareMap())

        val missing = robot.servo(
            name = "claw",
            reverse = true,
            initialPosition = 0.5,
            minPosition = 0.2,
            maxPosition = 0.8
        )

        assertFalse(robot.servos.containsKey("claw"))
        assertTrue(robot.servos.isEmpty())
        assertEquals("NoOpServo(claw)", missing.toString())
        assertEquals(Servo.Direction.REVERSE, missing.direction)
        assertEquals(0.5, missing.position, 1e-9)

        missing.position = 1.5
        assertEquals(1.0, missing.position, 1e-9)

        assertSame(missing, robot.servo("claw"))
    }

    @Test
    fun validatesInitialPositionAndScaleRange() {
        val hardwareMap = testHardwareMap {
            register("tomServo", fakeServo().servo)
        }
        val robot = Robot(hardwareMap)

        assertFailsWith<IllegalArgumentException> {
            robot.servo("invalidPos", deviceName = "tomServo", initialPosition = Double.NaN)
        }
        assertFailsWith<IllegalArgumentException> {
            robot.servo("missingInvalidPos", initialPosition = Double.POSITIVE_INFINITY)
        }
        assertFailsWith<IllegalArgumentException> {
            robot.servo("missingInvalidRange", minPosition = 0.8, maxPosition = 0.2)
        }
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

    private fun testHardwareMap(configure: FakeHardwareMap.() -> Unit = {}): FakeHardwareMap {
        return FakeHardwareMap().apply {
            register("odo", fakePinpoint())
            register("limelight", Limelight3A(null, "limelight", InetAddress.getLoopbackAddress()))
            configure()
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

    private class FakeServoState(
        val servo: Servo,
        var scaledRange: Pair<Double, Double>? = null
    )

    private fun fakeServo(): FakeServoState {
        var direction = Servo.Direction.FORWARD
        var position = 0.0
        lateinit var state: FakeServoState

        val servo = Proxy.newProxyInstance(
            Servo::class.java.classLoader,
            arrayOf(Servo::class.java)
        ) { proxy, method, args ->
            when (method.name) {
                "setDirection" -> {
                    direction = args!![0] as Servo.Direction
                    null
                }
                "getDirection" -> direction
                "setPosition" -> {
                    position = (args!![0] as Double).coerceIn(Servo.MIN_POSITION, Servo.MAX_POSITION)
                    null
                }
                "getPosition" -> position
                "scaleRange" -> {
                    val min = (args!![0] as Double).coerceIn(Servo.MIN_POSITION, Servo.MAX_POSITION)
                    val max = (args[1] as Double).coerceIn(Servo.MIN_POSITION, Servo.MAX_POSITION)
                    require(min < max) { "min must be less than max" }
                    state.scaledRange = min to max
                    null
                }
                "toString" -> "FakeServo"
                "hashCode" -> System.identityHashCode(proxy)
                "equals" -> proxy === args?.firstOrNull()
                else -> when (method.returnType) {
                    Double::class.javaPrimitiveType -> 0.0
                    Int::class.javaPrimitiveType -> 0
                    Boolean::class.javaPrimitiveType -> false
                    String::class.java -> "fakeServo"
                    Servo.Direction::class.java -> Servo.Direction.FORWARD
                    HardwareDevice.Manufacturer::class.java -> HardwareDevice.Manufacturer.Unknown
                    else -> null
                }
            }
        } as Servo

        state = FakeServoState(servo)
        return state
    }
}
