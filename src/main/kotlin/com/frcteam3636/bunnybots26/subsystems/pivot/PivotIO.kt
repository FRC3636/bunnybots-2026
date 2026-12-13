package com.frcteam3636.bunnybots26.subsystems.pivot
import com.ctre.phoenix6.configs.TalonFXConfiguration
import com.ctre.phoenix6.controls.MotionMagicVoltage
import com.ctre.phoenix6.signals.InvertedValue
import com.ctre.phoenix6.signals.NeutralModeValue
import com.frcteam3636.bunnybots26.CTREDeviceId
import com.frcteam3636.bunnybots26.TalonFX
import com.frcteam3636.bunnybots26.utils.math.*
import com.frcteam3636.bunnybots26.utils.math.amps
import com.frcteam3636.bunnybots26.utils.math.degrees
import com.frcteam3636.bunnybots26.utils.math.radians
import com.frcteam3636.bunnybots26.utils.math.volts
import edu.wpi.first.units.measure.Angle
import edu.wpi.first.units.measure.Voltage
import org.littletonrobotics.junction.Logger
import org.team9432.annotation.Logged
import kotlin.math.sin


@Logged
open class PivotInputs{
    var pivotAngle = 0.degrees
    var desiredAngle = 0.radians
    var voltage = 0.volts
    var current = 0.amps
}

interface PivotIO{
    fun setSpeed(percentage: Double)
    fun setVoltage(volts: Voltage)
    fun updateInputs(inputs: PivotInputs)
    fun goToPivotAngle(angle: Angle)
    fun setPivotAngle(angle: Angle)

}

class PivotIOReal : PivotIO{
    var setPoint = 0.0.degrees
    private val positionControl = MotionMagicVoltage(0.0)

    private val pivotMotor = TalonFX(CTREDeviceId.IntakePivotMotor).apply {
        configurator.apply(TalonFXConfiguration().apply {
            Slot0.apply {
                pidGains = PID_GAINS
            }

            MotionMagic.apply {
                MotionMagicCruiseVelocity = PROFILE_CRUISE_VELOCITY.inRotationsPerSecond()
                MotionMagicAcceleration = PROFILE_ACCELERATION.inRotationsPerSecondPerSecond()
                MotionMagicJerk = PROFILE_JERK
            }

            Feedback.apply {
                SensorToMechanismRatio = Motor_TO_PIVOT_GEAR_RATIO
            }

            MotorOutput.apply {
                NeutralMode = NeutralModeValue.Brake
                Inverted = PIVOT_MOTOR_DIRECTION
            }

        })
    }

//    private val encoder = CANcoder(CTREDeviceId.PivotEncoder).apply {
//        configurator.apply(
//            CANcoderConfiguration().apply {
//                MagnetSensor.apply {
//                    SensorDirection = SensorDirectionValue.Clockwise_Positive
//                    AbsoluteSensorDiscontinuityPoint = DISCONTINUITY_POINT
//                    MagnetOffset = MAGNET_OFFSET
//                }
//            }
//
//        )
//        setPosition(0.0)
//    }
    override fun setSpeed(percentage: Double) {
       pivotMotor.set(percentage)
    }

    override fun setVoltage(volts: Voltage) {
        pivotMotor.setVoltage(volts.inVolts())
    }

    override fun updateInputs(inputs: PivotInputs) {
        inputs.voltage = pivotMotor.motorVoltage.value
        inputs.current = pivotMotor.supplyCurrent.value
        inputs.desiredAngle = setPoint.inDegrees().degrees
        inputs.pivotAngle = pivotMotor.position.value
    }

    override fun goToPivotAngle(angle: Angle) {
        if(angle !in PIVOT_MIN..PIVOT_MAX){
            println("Bad Pivot angle: $angle")
            return
        }
        setPoint = angle
        Logger.recordOutput("Pivot Setpoint", angle)
        pivotMotor.setControl(positionControl.withPosition(angle))
    }


    override fun setPivotAngle(angle: Angle) {
        pivotMotor.setPosition(angle)
        println("Set PivotAngle: $angle")
    }


    companion object Constants {
        val PID_GAINS = PIDGains(150.0,0.0,1.0)
        val PROFILE_CRUISE_VELOCITY = 1000.0.degreesPerSecond
        val PROFILE_ACCELERATION = 10000.degreesPerSecondPerSecond
        val PROFILE_JERK = 150.0
        val PIVOT_MOTOR_DIRECTION = InvertedValue.Clockwise_Positive
        val PIVOT_MAX = 180.degrees
        val PIVOT_MIN = 0.0.degrees
        val Motor_TO_PIVOT_GEAR_RATIO = 2048.0 / 105.0
    }
}

