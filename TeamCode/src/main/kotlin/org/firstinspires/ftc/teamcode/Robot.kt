package org.firstinspires.ftc.teamcode

import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.DcMotorSimple
import com.qualcomm.robotcore.hardware.HardwareDevice
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.hardware.Servo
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
    private val customServos = mutableMapOf<String, Servo>()
    private val missingServos = mutableMapOf<String, Servo>()
    private val motorLuts = mutableMapOf<String, MotorLut>()

    val motors: Map<String, DcMotor> = Collections.unmodifiableMap(customMotors)
    val servos: Map<String, Servo> = Collections.unmodifiableMap(customServos)
    val luts: Map<String, MotorLut> = Collections.unmodifiableMap(motorLuts)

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

    /**
     * Retrieves and configures a [Servo] from [hardwareMap], caching it under [name].
     * Returns a no-op [Servo] if [deviceName] is not present in [hardwareMap].
     *
     * Example:
     * ```
     * val clawServo = robot.servo("claw", initialPosition = 0.0)
     * ```
     */
    fun servo(
        name: String,
        deviceName: String = name,
        reverse: Boolean = false,
        initialPosition: Double? = null,
        minPosition: Double? = null,
        maxPosition: Double? = null,
        configure: Servo.() -> Unit = {}
    ): Servo {
        customServos[name]?.let { return it }
        missingServos[name]?.let { return it }

        val servo = findServo(deviceName, reverse, initialPosition, minPosition, maxPosition, configure)
        if (servo != null) {
            customServos[name] = servo
            return servo
        }
        return missingServos.getOrPut(name) {
            noOpServo(deviceName).applyServoConfig(reverse, initialPosition, minPosition, maxPosition, configure)
        }
    }

    /**
     * Registers or replaces a [MotorLut] for the motor named [name].
     */
    fun motorLut(name: String, lut: MotorLut): MotorLut {
        motorLuts[name] = lut
        return lut
    }

    /**
     * Creates and registers a [MotorLut] for the motor named [name].
     *
     * Example:
     * ```
     * robot.motorLut("launcher", 1.0 to 0.45, 2.0 to 0.65, 3.0 to 0.85, interpolate = true)
     * ```
     */
    fun motorLut(
        name: String,
        vararg entries: Pair<Double, Double>,
        interpolate: Boolean = false
    ): MotorLut {
        return motorLut(name, MotorLut(*entries, interpolate = interpolate))
    }

    fun lut(name: String): MotorLut? = motorLuts[name]

    /**
     * Sets the power of motor [name] using its registered [MotorLut] for [value].
     * Pass [interpolate] to override the LUT's default flag for this call.
     */
    fun setMotorPowerFromLut(
        name: String,
        value: Double,
        interpolate: Boolean? = null
    ): Double {
        val lut = checkNotNull(motorLuts[name]) { "No LUT registered for motor '$name'" }
        return lut.apply(motor(name), value, interpolate ?: lut.interpolate)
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

    private fun findServo(
        deviceName: String,
        reverse: Boolean = false,
        initialPosition: Double? = null,
        minPosition: Double? = null,
        maxPosition: Double? = null,
        configure: Servo.() -> Unit = {}
    ): Servo? {
        val servo = hardwareMap.tryGet(Servo::class.java, deviceName) ?: return null
        return servo.applyServoConfig(reverse, initialPosition, minPosition, maxPosition, configure)
    }

    private fun Servo.applyServoConfig(
        reverse: Boolean,
        initialPosition: Double?,
        minPosition: Double?,
        maxPosition: Double?,
        configure: Servo.() -> Unit
    ): Servo {
        direction = if (reverse) Servo.Direction.REVERSE else Servo.Direction.FORWARD
        if (minPosition != null || maxPosition != null) {
            scaleRange(minPosition ?: Servo.MIN_POSITION, maxPosition ?: Servo.MAX_POSITION)
        }
        if (initialPosition != null) {
            require(initialPosition.isFinite()) { "Initial servo position must be finite, got $initialPosition" }
            position = initialPosition.coerceIn(Servo.MIN_POSITION, Servo.MAX_POSITION)
        }
        configure()
        return this
    }

    private fun noOpServo(deviceName: String): Servo {
        var currentDirection = Servo.Direction.FORWARD
        var currentPosition = 0.0

        return Proxy.newProxyInstance(
            Servo::class.java.classLoader,
            arrayOf(Servo::class.java)
        ) { proxy, method, args ->
            when (method.name) {
                "setDirection" -> {
                    currentDirection = args!![0] as Servo.Direction
                    null
                }
                "getDirection" -> currentDirection
                "setPosition" -> {
                    val requested = args!![0] as Double
                    if (requested.isFinite()) {
                        currentPosition = requested.coerceIn(Servo.MIN_POSITION, Servo.MAX_POSITION)
                    }
                    null
                }
                "getPosition" -> currentPosition
                "scaleRange" -> {
                    val min = (args!![0] as Double).coerceIn(Servo.MIN_POSITION, Servo.MAX_POSITION)
                    val max = (args[1] as Double).coerceIn(Servo.MIN_POSITION, Servo.MAX_POSITION)
                    require(min < max) { "min must be less than max" }
                    null
                }
                "resetDeviceConfigurationForOpMode" -> {
                    currentDirection = Servo.Direction.FORWARD
                    null
                }
                "toString" -> "NoOpServo($deviceName)"
                "hashCode" -> System.identityHashCode(proxy)
                "equals" -> proxy === args?.firstOrNull()
                else -> when (method.returnType) {
                    Double::class.javaPrimitiveType -> 0.0
                    Int::class.javaPrimitiveType -> 0
                    Boolean::class.javaPrimitiveType -> false
                    String::class.java -> deviceName
                    Servo.Direction::class.java -> Servo.Direction.FORWARD
                    HardwareDevice.Manufacturer::class.java -> HardwareDevice.Manufacturer.Unknown
                    else -> null
                }
            }
        } as Servo
    }
}
