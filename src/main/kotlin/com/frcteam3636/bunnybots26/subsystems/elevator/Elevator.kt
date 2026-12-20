package com.frcteam3636.bunnybots26.subsystems.elevator

import com.frcteam3636.bunnybots26.robot.Robot
import com.frcteam3636.bunnybots26.utils.math.inInches
import com.frcteam3636.bunnybots26.utils.math.inches
import com.frcteam3636.bunnybots26.utils.math.meters
import edu.wpi.first.units.measure.Distance
import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.Commands
import edu.wpi.first.wpilibj2.command.Subsystem
import org.littletonrobotics.junction.Logger
import kotlin.math.min

object Elevator : Subsystem {
    private val io : ElevatorIO = when(Robot.model){
        Robot.Model.SIMULATION -> ElevatorIOReal()
        Robot.Model.COMPETITION -> ElevatorIOReal()
    }

    val inputs = LoggedElevatorInputs()

    var currentSetpoint = Position.Stowed
    var nextScoringSetpoint = Position.ScoreHigh

    var offset = 0.inches

    override fun periodic() {
        io.updateInputs(inputs)
        Logger.processInputs("Elevator", inputs)
        Logger.recordOutput("Elevator/Offset", offset)
    }

    fun goToPosition(position: Position): Command = Commands.run({
        currentSetpoint = position
        io.runToHeight(maxOf(minOf(position.height + offset, ElevatorIOReal.MAX_HEIGHT), 0.inches))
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

    fun increaseOffset(): Command = Commands.runOnce(
        { offset += 0.25.inches }
    )

    fun decreaseOffset(): Command = Commands.runOnce(
        { offset -= 0.25.inches }
    )

    fun resetOffset(): Command = Commands.runOnce(
        { offset = 0.inches }
    )

}

enum class Position(val height: Distance){
    Stowed(10.inches),
    IntakeHigh(0.567.meters + 5.3.inches),
    IntakeLow(0.0.inches),
    Knock(3.inches),
    ScoreHigh(1.9.meters + 1.inches),;

    fun getDistanceForward(): Distance {
        return this.height * ElevatorIOReal.ELEVATOR_SLOPE
    }
}