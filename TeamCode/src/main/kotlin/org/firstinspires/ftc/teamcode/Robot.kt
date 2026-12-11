package org.firstinspires.ftc.teamcode

import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.DcMotorSimple
import com.qualcomm.robotcore.hardware.HardwareDevice
import com.qualcomm.robotcore.hardware.HardwareMap
import java.lang.reflect.Proxy
import java.util.Collections
import kotlin.math.abs
import kotlin.math.max

open class Robot(
    private val hardwareMap: HardwareMap,
    configure: Robot.() -> Unit = {}
) {
    val odometry = Odometry(hardwareMap)
    val vision = Vision(hardwareMap)

    private val customMotors = mutableMapOf<String, DcMotor>()
    private val missingMotors = mutableMapOf<String, DcMotor>()

    val motors: Map<String, DcMotor> = Collections.unmodifiableMap(customMotors)

    private val frontLeftDrive = findMotor("leftFront", reverse = true, mode = DcMotor.RunMode.RUN_USING_ENCODER)
    private val frontRightDrive = findMotor("rightFront", mode = DcMotor.RunMode.RUN_USING_ENCODER)
    private val backLeftDrive = findMotor("leftBack", reverse = true, mode = DcMotor.RunMode.RUN_USING_ENCODER)
    private val backRightDrive = findMotor("rightBack", mode = DcMotor.RunMode.RUN_USING_ENCODER)

    init {
        configure()
    }

    /**
     * Example:
     * ```
     * val launcherMotor = robot.motor("launcher")
     * ```
     */
    fun motor(
        name: String,
        deviceName: String = name,
        reverse: Boolean = false,
        mode: DcMotor.RunMode? = null,
        zeroPowerBehavior: DcMotor.ZeroPowerBehavior? = null,
        configure: DcMotor.() -> Unit = {}
    ): DcMotor {
        customMotors[name]?.let { return it }
        missingMotors[name]?.let { return it }

        val motor = findMotor(deviceName, reverse, mode, zeroPowerBehavior, configure)
        if (motor != null) {
            customMotors[name] = motor
            return motor
        }
        return missingMotors.getOrPut(name) { noOpMotor(deviceName) }
    }

    fun drive(forward: Double, right: Double, rotate: Double) {
        val frontLeftPower = forward + right + rotate
        val frontRightPower = forward - right - rotate
        val backRightPower = forward + right - rotate
        val backLeftPower = forward - right + rotate
        val maxPower = max(
            1.0,
            max(
                max(abs(frontLeftPower), abs(frontRightPower)),
                max(abs(backLeftPower), abs(backRightPower))
            )
        )

        frontLeftDrive?.power = frontLeftPower / maxPower
        frontRightDrive?.power = frontRightPower / maxPower
        backLeftDrive?.power = backLeftPower / maxPower
        backRightDrive?.power = backRightPower / maxPower
    }

    /**
     * This shouldn't typically be used. Only use this when there is explicitly no other motor.
     */
    fun stopDriveTrain() {
        drive(0.0, 0.0, 0.0)
    }

    /**
     * Stop all motors attached to the robot object.
     */
    fun stopAll() {
        stopDriveTrain()
        customMotors.values.forEach { it.power = 0.0 }
    }

    private fun findMotor(
        deviceName: String,
        reverse: Boolean = false,
        mode: DcMotor.RunMode? = null,
        zeroPowerBehavior: DcMotor.ZeroPowerBehavior? = null,
        configure: DcMotor.() -> Unit = {}
    ): DcMotor? {
        val motor = hardwareMap.tryGet(DcMotor::class.java, deviceName) ?: return null
        return motor.apply {
            direction = if (reverse) DcMotorSimple.Direction.REVERSE else DcMotorSimple.Direction.FORWARD
            if (mode != null) this.mode = mode
            if (zeroPowerBehavior != null) this.zeroPowerBehavior = zeroPowerBehavior
            configure()
        }
    }

    private fun noOpMotor(deviceName: String): DcMotor {
        return Proxy.newProxyInstance(
            DcMotor::class.java.classLoader,
            arrayOf(DcMotor::class.java)
        ) { proxy, method, args ->
            when (method.name) {
                "toString" -> "NoOpDcMotor($deviceName)"
                "hashCode" -> System.identityHashCode(proxy)
                "equals" -> proxy === args?.firstOrNull()
                else -> when (method.returnType) {
                    Double::class.javaPrimitiveType -> 0.0
                    Int::class.javaPrimitiveType -> 0
                    Boolean::class.javaPrimitiveType -> false
                    String::class.java -> deviceName
                    DcMotorSimple.Direction::class.java -> DcMotorSimple.Direction.FORWARD
                    DcMotor.RunMode::class.java -> DcMotor.RunMode.RUN_WITHOUT_ENCODER
                    DcMotor.ZeroPowerBehavior::class.java -> DcMotor.ZeroPowerBehavior.UNKNOWN
                    HardwareDevice.Manufacturer::class.java -> HardwareDevice.Manufacturer.Unknown
                    else -> null
                }
            }
        } as DcMotor
    }
}
