package com.frcteam3636.bunnybots26.subsystems.elevator

import com.ctre.phoenix6.BaseStatusSignal
import com.ctre.phoenix6.configs.TalonFXConfiguration
import com.ctre.phoenix6.controls.Follower
import com.ctre.phoenix6.controls.MotionMagicVoltage
import com.ctre.phoenix6.signals.InvertedValue
import com.ctre.phoenix6.signals.MotorAlignmentValue
import com.ctre.phoenix6.signals.NeutralModeValue
import com.frcteam3636.bunnybots26.CTREDeviceId
import com.frcteam3636.bunnybots26.TalonFX
import com.frcteam3636.bunnybots26.utils.math.*
import edu.wpi.first.units.measure.Distance
import edu.wpi.first.units.measure.Voltage
import org.team9432.annotation.Logged

@Logged
open class ElevatorInputs {
    var leftMotorVelocity = 0.metersPerSecond
    var rightMotorVelocity = 0.metersPerSecond
    var leftMotorCurrent = 0.amps
    var rightMotorCurrent = 0.amps
    var leftMotorPosition = 0.rotations
    var rightMotorPosition = 0.rotations
    var height = 0.meters
    var setpoint = 0.meters
    var leftMotorVoltage = 0.volts
    var rightMotorVoltage = 0.volts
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
            Inverted = InvertedValue.Clockwise_Positive
            NeutralMode = NeutralModeValue.Coast
        }
        CurrentLimits.apply {
            SupplyCurrentLimit = 40.0
            SupplyCurrentLowerLimit = 30.0
            SupplyCurrentLowerTime = 1.0
        }
    }
    var rightMotorConfig = TalonFXConfiguration().apply {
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
            Inverted = InvertedValue.Clockwise_Positive
            NeutralMode = NeutralModeValue.Coast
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
        rightMotor.configurator.apply(rightMotorConfig)
//        setControl(Follower(CTREDeviceId.LeftElevatorMotor.num, MotorAlignmentValue.Opposed))
        BaseStatusSignal.setUpdateFrequencyForAll(
            100.0,
            leftMotor.position,
            rightMotor.position,
            leftMotor.velocity,
            rightMotor.supplyCurrent,
            leftMotor.supplyCurrent
        )
        leftMotor.optimizeBusUtilization()
        rightMotor.optimizeBusUtilization()
    }

    override fun updateInputs(inputs: ElevatorInputs) {
        inputs.leftMotorVelocity = leftMotor.velocity.value.toLinear(SPOOL_RADIUS)
        inputs.rightMotorVelocity = rightMotor.velocity.value.toLinear(SPOOL_RADIUS)
        inputs.rightMotorCurrent = leftMotor.supplyCurrent.value
        inputs.leftMotorCurrent = leftMotor.supplyCurrent.value
        inputs.leftMotorPosition = leftMotor.position.value
        inputs.rightMotorPosition = rightMotor.position.value
        val height = leftMotor.position.value.toLinear(SPOOL_RADIUS)
        inputs.height = height
        inputs.setpoint = setPoint
        inputs.leftMotorVoltage = leftMotor.supplyVoltage.value
        inputs.rightMotorVoltage = rightMotor.supplyVoltage.value
    }

    override fun setVoltage(voltage: Voltage) {
        leftMotor.setVoltage(voltage.inVolts())
        rightMotor.set(voltage.inVolts())
    }

    override fun runToHeight(height: Distance) {
        setPoint = height
        if(height !in MIN_HEIGHT..MAX_HEIGHT){ return }
        val desiredMotorAngle = height.toAngular(SPOOL_RADIUS)
        val controlRequest = MotionMagicVoltage(desiredMotorAngle)
        leftMotor.setControl(controlRequest)
        rightMotor.setControl(controlRequest)
    }

    override fun setEncoderPosition(position: Distance) {
        leftMotor.setPosition(position.toAngular(SPOOL_RADIUS))
        rightMotor.setPosition(position.toAngular(SPOOL_RADIUS))
    }

    override fun setBrakeMode(enabled: Boolean) {
        leftMotor.setNeutralMode(NeutralModeValue.Coast)
        rightMotor.setNeutralMode(NeutralModeValue.Coast)
    }

    companion object Constants {
        val PROFILE_ACCELERATION = 20.0
        val PROFILE_JERK = 10.0
        val PROFILE_VELOCITY = 200.rotationsPerSecond
        val PID_GAINS = PIDGains(200.0, 0.0, 0.0)
        val ROTOR_TO_MECHANISM_GEAR_RATIO = 405.0 / 64.0
        val SPOOL_RADIUS = (5.0).inches
        val MAX_HEIGHT = 75.0.inches
        val MIN_HEIGHT = 0.meters
        val MAX_FORWARD_EXTENSION = 17.097.inches
        val ELEVATOR_SLOPE = MAX_FORWARD_EXTENSION / MAX_HEIGHT
    }
}


