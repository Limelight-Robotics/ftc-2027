package org.firstinspires.ftc.teamcode

import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.DcMotorSimple
import com.qualcomm.robotcore.hardware.HardwareDevice
import java.lang.reflect.Proxy
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertFailsWith
import kotlin.test.assertTrue

class MotorLutTest {
    @Test
    fun emptyLutReturnsZeroAndAppliesZeroPower() {
        val lut = MotorLut()
        val motor = fakeMotor()
        motor.power = 0.75

        assertTrue(lut.isEmpty())
        assertEquals(0.0, lut.powerFor(1.5), 1e-9)
        assertEquals(0.0, lut.apply(motor, 1.5), 1e-9)
        assertEquals(0.0, motor.power, 1e-9)
    }

    @Test
    fun singleEntryReturnsThatPowerEverywhere() {
        val lut = MotorLut(2.0 to 0.6)

        assertEquals(0.6, lut.powerFor(0.5), 1e-9)
        assertEquals(0.6, lut.powerFor(2.0), 1e-9)
        assertEquals(0.6, lut.powerFor(5.0), 1e-9)
        assertEquals(0.6, lut.powerFor(0.5, interpolate = true), 1e-9)
        assertEquals(0.6, lut.powerFor(5.0, interpolate = true), 1e-9)
    }

    @Test
    fun nearestLookupSelectsClosestEntryPower() {
        val lut = MotorLut(
            3.0 to 0.90,
            1.0 to 0.40,
            2.0 to 0.65
        )

        assertEquals(listOf(1.0 to 0.40, 2.0 to 0.65, 3.0 to 0.90), lut.entries())
        assertEquals(0.40, lut.powerFor(0.2), 1e-9)
        assertEquals(0.40, lut.powerFor(1.0), 1e-9)
        assertEquals(0.40, lut.powerFor(1.4), 1e-9)
        assertEquals(0.40, lut.powerFor(1.5), 1e-9)
        assertEquals(0.65, lut.powerFor(1.6), 1e-9)
        assertEquals(0.90, lut.powerFor(2.6), 1e-9)
        assertEquals(0.90, lut.powerFor(10.0), 1e-9)
    }

    @Test
    fun interpolateFlagCalculatesLinearValuesBetweenEntries() {
        val lut = MotorLut(
            1.0 to 0.40,
            2.0 to 0.80,
            4.0 to 1.00,
            interpolate = true
        )

        assertEquals(0.40, lut.powerFor(0.5), 1e-9)
        assertEquals(0.40, lut.powerFor(1.0), 1e-9)
        assertEquals(0.50, lut.powerFor(1.25), 1e-9)
        assertEquals(0.60, lut.powerFor(1.5), 1e-9)
        assertEquals(0.80, lut.powerFor(2.0), 1e-9)
        assertEquals(0.90, lut.powerFor(3.0), 1e-9)
        assertEquals(1.00, lut.powerFor(4.0), 1e-9)
        assertEquals(1.00, lut.powerFor(6.0), 1e-9)

        // Per-call override back to nearest-neighbor
        assertEquals(0.40, lut.powerFor(1.25, interpolate = false), 1e-9)
    }

    @Test
    fun appliesPowerToMotorViaApplyAndExtension() {
        val lut = MotorLut(
            1.0 to 0.40,
            2.0 to 0.80
        )
        val motor = fakeMotor()

        val appliedNearest = lut.apply(motor, 1.3)
        assertEquals(0.40, appliedNearest, 1e-9)
        assertEquals(0.40, motor.power, 1e-9)

        val appliedCalculated = motor.setPower(lut, 1.5, interpolate = true)
        assertEquals(0.60, appliedCalculated, 1e-9)
        assertEquals(0.60, motor.power, 1e-9)

        lut.interpolate = true
        val appliedWithFlag = motor.setPower(lut, 1.75)
        assertEquals(0.70, appliedWithFlag, 1e-9)
        assertEquals(0.70, motor.power, 1e-9)
    }

    @Test
    fun clampsMotorPowersAndHandlesZeroAndNanSafely() {
        val lut = MotorLut(
            mapOf(
                -0.0 to -1.5,
                2.0 to 1.5
            )
        )

        assertEquals(-1.0, lut.powerFor(0.0), 1e-9)
        assertEquals(1.0, lut.powerFor(2.0), 1e-9)
        assertEquals(0.0, lut.powerFor(1.0, interpolate = true), 1e-9)
        assertEquals(0.0, lut.powerFor(Double.NaN), 1e-9)
    }

    @Test
    fun rejectsNonFiniteEntries() {
        val lut = MotorLut()
        assertFailsWith<IllegalArgumentException> { lut.put(Double.NaN, 0.5) }
        assertFailsWith<IllegalArgumentException> { lut.put(Double.POSITIVE_INFINITY, 0.5) }
        assertFailsWith<IllegalArgumentException> { lut.put(1.0, Double.NaN) }
        assertFailsWith<IllegalArgumentException> { lut.put(1.0, Double.NEGATIVE_INFINITY) }
    }

    private fun fakeMotor(): DcMotor {
        var currentPower = 0.0
        return Proxy.newProxyInstance(
            DcMotor::class.java.classLoader,
            arrayOf(DcMotor::class.java)
        ) { proxy, method, args ->
            when (method.name) {
                "setPower" -> {
                    currentPower = args!![0] as Double
                    null
                }
                "getPower" -> currentPower
                "toString" -> "FakeDcMotor"
                "hashCode" -> System.identityHashCode(proxy)
                "equals" -> proxy === args?.firstOrNull()
                else -> when (method.returnType) {
                    Double::class.javaPrimitiveType -> 0.0
                    Int::class.javaPrimitiveType -> 0
                    Boolean::class.javaPrimitiveType -> false
                    String::class.java -> "fakeMotor"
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
