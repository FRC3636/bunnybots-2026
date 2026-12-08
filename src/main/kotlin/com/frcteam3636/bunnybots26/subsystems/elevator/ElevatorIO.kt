package com.frcteam3636.bunnybots26.subsystems.elevator

import com.ctre.phoenix6.BaseStatusSignal
import com.ctre.phoenix6.configs.TalonFXConfiguration
import com.ctre.phoenix6.controls.Follower
import com.ctre.phoenix6.controls.MotionMagicVoltage
import com.ctre.phoenix6.signals.MotorAlignmentValue
import com.ctre.phoenix6.signals.NeutralModeValue
import com.frcteam3636.bunnybots26.CTREDeviceId
import com.frcteam3636.bunnybots26.TalonFX
import com.frcteam3636.bunnybots26.utils.math.*
import edu.wpi.first.math.geometry.Translation3d
import edu.wpi.first.units.measure.Distance
import edu.wpi.first.units.measure.Voltage
import org.team9432.annotation.Logged
import kotlin.math.cos
import kotlin.math.tan

@Logged
open class ElevatorInputs() {
    var leftMotorVelocity = 0.metersPerSecond
    var rightMotorVelocity = 0.metersPerSecond
    var leftMotorHeight = 0.meters
    var rightMotorHeight = 0.meters
    var leftMotorCurrent = 0.amps
    var rightMotorCurrent = 0.amps
    var setpoint = 0.meters
    var extension = Translation3d()
}

interface ElevatorIO {
    fun updateInputs(inputs: ElevatorInputs)

    fun setVoltage(voltage: Voltage)

    fun runToHeight(height: Distance)

    fun setEncoderPosition(position: Distance)

    fun setBrakeMode(enabled: Boolean)
}

class ElevatorIOReal : ElevatorIO {
    var motorConfig = TalonFXConfiguration().apply {
        Slot0.apply {
            pidGains = PID_GAINS
        }

        Feedback.apply {
            SensorToMechanismRatio = ROTOR_TO_MECHANISM_GEAR_RATIO
        }

        MotionMagic.apply {
            MotionMagicCruiseVelocity = PROFILE_VELOCITY.inRotationsPerSecond()
            MotionMagicJerk = PROFILE_JERK
            MotionMagicAcceleration = PROFILE_ACCELERATION
        }

        MotorOutput.apply {
            NeutralMode = NeutralModeValue.Brake
        }

        CurrentLimits.apply {
            SupplyCurrentLimit = 40.0
            SupplyCurrentLowerLimit = 30.0
            SupplyCurrentLowerTime = 1.0
        }

    }
    var setPoint = 0.0.meters
    var leftMotor = TalonFX(CTREDeviceId.LeftElevatorMotor)
    var rightMotor = TalonFX(CTREDeviceId.RightElevatorMotor)

    init{
        leftMotor.configurator.apply(motorConfig)
        rightMotor.configurator.apply(motorConfig)

        rightMotor.setControl(Follower(CTREDeviceId.LeftElevatorMotor.num, MotorAlignmentValue.Opposed))

        BaseStatusSignal.setUpdateFrequencyForAll(
            100.0,
            leftMotor.position,
            rightMotor.position,
            leftMotor.velocity,
            rightMotor.velocity,
            rightMotor.supplyCurrent,
            leftMotor.supplyCurrent
        )
        leftMotor.optimizeBusUtilization()
        rightMotor.optimizeBusUtilization()

    }

    override fun updateInputs(inputs: ElevatorInputs) {
        inputs.leftMotorVelocity = leftMotor.velocity.value.toLinear(SPOOL_RADIUS)
        inputs.rightMotorVelocity = rightMotor.velocity.value.toLinear(SPOOL_RADIUS)

        inputs.rightMotorCurrent = rightMotor.supplyCurrent.value
        inputs.leftMotorCurrent = leftMotor.supplyCurrent.value

        inputs.leftMotorHeight = leftMotor.position.value.toLinear(SPOOL_RADIUS)
        inputs.rightMotorHeight = rightMotor.position.value.toLinear(SPOOL_RADIUS)

        inputs.setpoint = setPoint
        inputs.extension = Translation3d(
            0.meters,
            inputs.leftMotorHeight/tan(ELEVATOR_ANGLE.inRadians()),
            inputs.leftMotorHeight/cos(ELEVATOR_ANGLE.inRadians())
        )
    }

    override fun setVoltage(voltage: Voltage) {
        leftMotor.setVoltage(voltage.inVolts())
    }

    override fun runToHeight(height: Distance) {
        val desiredExtension = height/cos(ELEVATOR_ANGLE.inRadians())

        if(desiredExtension !in MIN_HEIGHT..MAX_HEIGHT){ return }

        setPoint = height

        val desiredMotorAngle = desiredExtension.toAngular(SPOOL_RADIUS)
        val controlRequest = MotionMagicVoltage(desiredMotorAngle)

        leftMotor.setControl(controlRequest)
    }

    override fun setEncoderPosition(position: Distance) {
        leftMotor.setPosition(position.toAngular(SPOOL_RADIUS))
        rightMotor.setPosition(position.toAngular(SPOOL_RADIUS))
    }

    override fun setBrakeMode(enabled: Boolean) {
        if(enabled){
            leftMotor.setNeutralMode(NeutralModeValue.Brake)
            rightMotor.setNeutralMode(NeutralModeValue.Brake)
        }else{
            leftMotor.setNeutralMode(NeutralModeValue.Coast)
            rightMotor.setNeutralMode(NeutralModeValue.Coast)
        }
    }

    companion object Constants{
        val PROFILE_ACCELERATION = 50.0
        val PROFILE_JERK = 0.0
        private val PROFILE_VELOCITY = 350.inchesPerSecond.toAngular(1.meters)
        val PID_GAINS = PIDGains(5.0, 0.0, 0.0)
        val ROTOR_TO_MECHANISM_GEAR_RATIO = 3.0
        val SPOOL_RADIUS = 0.0.meters
        val MAX_HEIGHT = 0.4697476.meters
        val MIN_HEIGHT = 1.587373.meters
        val ELEVATOR_ANGLE = 68.750000.degrees
    }
}


