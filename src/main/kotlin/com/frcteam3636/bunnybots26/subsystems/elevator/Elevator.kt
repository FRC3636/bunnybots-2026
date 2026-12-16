package com.frcteam3636.bunnybots26.subsystems.elevator

import com.frcteam3636.bunnybots26.robot.Robot
import com.frcteam3636.bunnybots26.utils.math.inches
import com.frcteam3636.bunnybots26.utils.math.meters
import edu.wpi.first.units.measure.Distance
import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.Commands
import edu.wpi.first.wpilibj2.command.Subsystem
import org.littletonrobotics.junction.Logger

object Elevator : Subsystem {
    private val io : ElevatorIO = when(Robot.model){
        Robot.Model.SIMULATION -> ElevatorIOReal()
        Robot.Model.COMPETITION -> ElevatorIOReal()
    }

    val inputs = LoggedElevatorInputs()

    var currentSetpoint = Position.Stowed
    var nextScoringSetpoint = Position.ScoreHigh

    override fun periodic() {
        io.updateInputs(inputs)
        Logger.processInputs("Elevator", inputs)
    }

    fun goToPosition(position: Position): Command = Commands.run({
        currentSetpoint = position
        io.runToHeight(position.height)
    }, Elevator)

    fun goToScoreSetpoint(): Command = Commands.run({
        currentSetpoint = nextScoringSetpoint
        io.runToHeight(nextScoringSetpoint.height)
    }, Elevator)

    fun stow(): Command = Commands.run({
        currentSetpoint = Position.Stowed
        io.runToHeight(Position.Stowed.height)
    }, Elevator)

    fun zero(): Command = runOnce(
        { io.setEncoderPosition(0.meters) }
    )

    fun setBrakeMode(brake: Boolean): Command = Commands.runOnce(
        { io.setBrakeMode(brake) }
    )

}

enum class Position(val height: Distance){
    Stowed(10.inches),
    IntakeHigh(27.inches),
    IntakeLow(0.2.inches),
    ScoreHigh(76.inches),;

    fun getDistanceForward(): Distance {
        return this.height * ElevatorIOReal.ELEVATOR_SLOPE
    }
}