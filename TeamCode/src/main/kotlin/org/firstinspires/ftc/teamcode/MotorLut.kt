package org.firstinspires.ftc.teamcode

import com.qualcomm.robotcore.hardware.DcMotor
import java.util.TreeMap
import kotlin.math.abs

/**
 * Lookup table mapping numeric input values (such as target distance in meters)
 * to motor powers in [-1.0, 1.0].
 *
 * When [interpolate] is `false` (default), [powerFor] returns the power attached
 * to the closest key in the table. When [interpolate] is `true`, [powerFor]
 * linearly interpolates between the two bracketing keys (clamping to the endpoint
 * powers outside the table's key range).
 */
class MotorLut(
    entries: Iterable<Pair<Double, Double>> = emptyList(),
    var interpolate: Boolean = false
) {
    private val table = TreeMap<Double, Double>()

    constructor(
        vararg entries: Pair<Double, Double>,
        interpolate: Boolean = false
    ) : this(entries.asIterable(), interpolate)

    constructor(
        entries: Map<Double, Double>,
        interpolate: Boolean = false
    ) : this(entries.entries.map { it.key to it.value }, interpolate)

    init {
        for ((value, power) in entries) {
            put(value, power)
        }
    }

    val size: Int
        get() = table.size

    fun isEmpty(): Boolean = table.isEmpty()

    fun put(value: Double, power: Double): MotorLut {
        require(value.isFinite()) { "LUT key must be finite, got $value" }
        require(power.isFinite()) { "LUT motor power must be finite, got $power" }
        table[normalizeZero(value)] = power.coerceIn(-1.0, 1.0)
        return this
    }

    fun clear() {
        table.clear()
    }

    fun entries(): List<Pair<Double, Double>> = table.entries.map { it.key to it.value }

    /**
     * Returns the motor power for [value].
     *
     * Uses nearest-neighbor lookup when [interpolate] is `false`, or linear
     * interpolation between surrounding entries when [interpolate] is `true`.
     */
    fun powerFor(value: Double, interpolate: Boolean = this.interpolate): Double {
        if (table.isEmpty() || value.isNaN()) return 0.0
        val key = normalizeZero(value)
        val floor = table.floorEntry(key)
        val ceiling = table.ceilingEntry(key)

        if (floor == null) return ceiling!!.value
        if (ceiling == null) return floor.value
        if (floor.key == ceiling.key) return floor.value

        if (!interpolate) {
            val floorDistance = abs(key - floor.key)
            val ceilingDistance = abs(ceiling.key - key)
            return if (floorDistance <= ceilingDistance) floor.value else ceiling.value
        }

        val span = ceiling.key - floor.key
        val t = (key - floor.key) / span
        return (floor.value + t * (ceiling.value - floor.value)).coerceIn(-1.0, 1.0)
    }

    /**
     * Looks up or calculates the motor power for [value] and applies it to [motor].
     * Returns the applied motor power.
     */
    fun apply(
        motor: DcMotor,
        value: Double,
        interpolate: Boolean = this.interpolate
    ): Double {
        val power = powerFor(value, interpolate)
        motor.power = power
        return power
    }

    private fun normalizeZero(value: Double): Double = if (value == 0.0) 0.0 else value
}

/**
 * Sets this motor's power using [lut] for [value] and returns the applied power.
 */
fun DcMotor.setPower(
    lut: MotorLut,
    value: Double,
    interpolate: Boolean = lut.interpolate
): Double = lut.apply(this, value, interpolate)
