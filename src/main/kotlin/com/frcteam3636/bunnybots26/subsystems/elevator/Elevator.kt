package com.frcteam3636.bunnybots26.subsystems.elevator

import com.frcteam3636.bunnybots26.utils.math.amps
import com.frcteam3636.bunnybots26.utils.math.inMeters
import com.frcteam3636.bunnybots26.utils.math.inches
import com.frcteam3636.bunnybots26.utils.math.meters
import com.frcteam3636.bunnybots26.utils.math.volts
import com.frcteam3636.bunnybots26.robot.Robot
import edu.wpi.first.units.measure.Distance
import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.Commands
import edu.wpi.first.wpilibj2.command.Subsystem
import org.littletonrobotics.junction.Logger
import kotlin.math.abs

object Elevator : Subsystem {
    private val io : ElevatorIO = when(Robot.model){
        Robot.Model.SIMULATION -> ElevatorIOReal()
        Robot.Model.COMPETITION -> ElevatorIOReal()
    }

    val inputs = LoggedElevatorInputs()

    var currentSetpoint = Position.Stowed
    var nextSetpoint = Position.ScoreLow

    val isBlocked get() = inputs.leftMotorCurrent > Constants.CURRENT_LIMIT || inputs.rightMotorCurrent > Constants.CURRENT_LIMIT
    val isAtTarget get() = abs(inputs.height.inMeters() - currentSetpoint.height.inMeters()) < Constants.ELEVATOR_TOLERANCE.inMeters()

    override fun periodic() {
        io.updateInputs(inputs)
        Logger.processInputs("Elevator", inputs)
    }

    fun goToPosition(position: Position) = Commands.startEnd({
        currentSetpoint = position
        io.runToHeight(position.height)
    }, {}, Elevator)

    fun goToSetpoint(): Command = Commands.run({
        currentSetpoint = nextSetpoint
        io.runToHeight(nextSetpoint.height)
    })

    fun stow(): Command = Commands.startEnd({
        currentSetpoint = Position.Stowed
        io.runToHeight(Position.Stowed.height)
    }, {}, Elevator)

//    fun runHoming(): Command = runEnd(
//        { io.setVoltage((-1).volts) },
//        {
//            io.setVoltage(0.volts)
//            io.setEncoderPosition(0.meters)
//        }
//    ).until { isBlocked }


    fun runHoming(): Command = runOnce(
        { io.setEncoderPosition(0.meters) }
    )

    fun setBrakeMode(brake: Boolean): Command = Commands.run(
        { io.setBrakeMode(brake) },
    )

}

enum class Position(val height: Distance){
    Stowed(0.meters),
    IntakeHigh(30.inches),
    ScoreLow(0.5.meters),
    ScoreHigh(74.inches),;

    fun getDistanceForward(): Distance {
        return this.height * ElevatorIOReal.ELEVATOR_SLOPE
    }
}

object Constants{
    val ELEVATOR_TOLERANCE = 0.75.inches
    val CURRENT_LIMIT = 1.9.amps
}