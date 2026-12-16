package com.frcteam3636.bunnybots26.subsystems.elevator

import com.ctre.phoenix6.BaseStatusSignal
import com.ctre.phoenix6.configs.TalonFXConfiguration
import com.ctre.phoenix6.controls.MotionMagicVoltage
import com.ctre.phoenix6.signals.InvertedValue
import com.ctre.phoenix6.signals.NeutralModeValue
import com.frcteam3636.bunnybots26.CTREDeviceId
import com.frcteam3636.bunnybots26.TalonFX
import com.frcteam3636.bunnybots26.subsystems.elevator.Elevator.currentSetpoint
import com.frcteam3636.bunnybots26.utils.math.*
import edu.wpi.first.units.measure.Distance
import edu.wpi.first.units.measure.Voltage
import org.team9432.annotation.Logged
import kotlin.math.abs

@Logged
open class ElevatorInputs {
    var leftMotorVelocity = 0.metersPerSecond
    var rightMotorVelocity = 0.metersPerSecond
    var leftMotorCurrent = 0.amps
    var rightMotorCurrent = 0.amps
    var leftMotorPosition = 0.rotations
    var rightMotorPosition = 0.rotations
    var leftMotorVoltage = 0.volts
    var rightMotorVoltage = 0.volts
    var height = 0.meters
    var setpoint = 0.meters
    var isBlocked = false
    var isAtTarget =false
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
            kG = GRAVVITY_GAIN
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
//        CurrentLimits.apply {
//            SupplyCurrentLimit = 40.0
//            SupplyCurrentLowerLimit = 30.0
//            SupplyCurrentLowerTime = 1.0
//        }
    }

    var setPoint = 0.0.meters
    var leftMotor = TalonFX(CTREDeviceId.LeftElevatorMotor)
    var rightMotor = TalonFX(CTREDeviceId.RightElevatorMotor)

    init{
        leftMotor.configurator.apply(motorConfig)
        rightMotor.configurator.apply(motorConfig)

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
        inputs.leftMotorCurrent = leftMotor.supplyCurrent.value
        inputs.rightMotorCurrent = rightMotor.supplyCurrent.value
        inputs.leftMotorPosition = leftMotor.position.value
        inputs.rightMotorPosition = rightMotor.position.value
        inputs.height = inputs.leftMotorPosition.toLinear(SPOOL_RADIUS)
        inputs.setpoint = currentSetpoint.height
        inputs.leftMotorVoltage = leftMotor.motorVoltage.value
        inputs.rightMotorVoltage = rightMotor.motorVoltage.value
        inputs.isBlocked = inputs.leftMotorCurrent > CURRENT_LIMIT || inputs.rightMotorCurrent > CURRENT_LIMIT
        inputs.isAtTarget = abs(inputs.height.inMeters() - currentSetpoint.height.inMeters()) < ELEVATOR_TOLERANCE.inMeters()
    }

    override fun setVoltage(voltage: Voltage) {
        leftMotor.setVoltage(voltage.inVolts())
        rightMotor.setVoltage(voltage.inVolts())
    }

    private val mmRequest = MotionMagicVoltage(0.0)

    override fun runToHeight(height: Distance) {
        if(height !in MIN_HEIGHT..MAX_HEIGHT){ return }
        setPoint = height
        val controlRequest = mmRequest.withPosition(height.toAngular(SPOOL_RADIUS))
        leftMotor.setControl(controlRequest)
        rightMotor.setControl(controlRequest)
    }

    override fun setEncoderPosition(position: Distance) {
        leftMotor.setPosition(position.toAngular(SPOOL_RADIUS))
        rightMotor.setPosition(position.toAngular(SPOOL_RADIUS))
    }

    override fun setBrakeMode(enabled: Boolean) {
        val breakMode = when (enabled) {
            true -> NeutralModeValue.Brake
            false -> NeutralModeValue.Coast
        }
        leftMotor.setNeutralMode(breakMode)
        rightMotor.setNeutralMode(breakMode)
    }

    companion object Constants {
        val PID_GAINS = PIDGains(10.0, 0.0, 0.0)
        const val ROTOR_TO_MECHANISM_GEAR_RATIO = 405.0 / 64.0
        val SPOOL_RADIUS = (5.0).inches
        const val PROFILE_ACCELERATION = 50.0
        const val PROFILE_JERK = 0.0
        val PROFILE_VELOCITY = 100.inchesPerSecond.toAngular(SPOOL_RADIUS)
        val MAX_HEIGHT = 76.5.inches
        val MIN_HEIGHT = 0.meters
        val MAX_FORWARD_EXTENSION = 17.097.inches
        val ELEVATOR_SLOPE = MAX_FORWARD_EXTENSION / MAX_HEIGHT
        val ELEVATOR_TOLERANCE = 0.75.inches
        val CURRENT_LIMIT = 10.amps
        val GRAVVITY_GAIN = 1.5
    }
}


