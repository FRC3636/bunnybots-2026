package com.frcteam3636.bunnybots26.robot

import com.ctre.phoenix6.SignalLogger
import com.frcteam3636.bunnybots26.subsystems.drivetrain.Drivetrain
import com.frcteam3636.bunnybots26.subsystems.elevator.Elevator
import com.frcteam3636.bunnybots26.subsystems.elevator.Position
import com.frcteam3636.bunnybots26.subsystems.manipulator.Manipulator
import com.frcteam3636.bunnybots26.subsystems.pivot.Pivot
import com.frcteam3636.bunnybots26.utils.math.degrees
import com.frcteam3636.bunnybots26.utils.math.inches
import com.revrobotics.util.StatusLogger
import edu.wpi.first.math.geometry.Rotation2d
import edu.wpi.first.wpilibj2.command.Commands
import edu.wpi.first.wpilibj2.command.button.CommandJoystick
import edu.wpi.first.wpilibj2.command.button.CommandXboxController
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine

val joystickLeft = CommandJoystick(0)
val joystickRight = CommandJoystick(1)
val controller = CommandXboxController(2)

@Suppress("unused")
val joystickDev = CommandJoystick(3)

@Suppress("unused")
val controllerDev = CommandXboxController(4)

fun configureBindings() {

    /* main bindings */

//    joystickRight.button(1).whileTrue(
//        Elevator.goToPosition(Position.ScoreHigh)
//    )

//    joystickLeft.button(1).whileTrue(
//        Elevator.goToPosition(Position.ScoreLow)
//    )
//
//
//    joystickRight.button(10).onTrue(
//        Elevator.runHoming()
//    )
//
//    joystickRight.button(9).onTrue(
//        Elevator.setBrakeMode(true).ignoringDisable(true)
//    )



    joystickLeft.button(1).whileTrue(
        Drivetrain.alignToClosestPOIObjectDetected() //TODO(): Elevator distance forward based align logic
    )
    joystickLeft.button(2).whileTrue(
        Drivetrain.autoIntake()
    )

    joystickRight.button(1).whileTrue(
        Manipulator.outtake()
    )

    controller.leftTrigger().whileTrue(
        Commands.parallel(
            Manipulator.intake(),
            Pivot.goToPivotPosition(Pivot.Position.IntakeHigh),
            Elevator.goToPosition(Position.IntakeHigh),
        )
    )
    controller.rightBumper().whileTrue(
        Elevator.goToSetpoint()
    )
    controller.y().onTrue(
        Commands.runOnce(
            { Elevator.nextSetpoint = Position.ScoreHigh }
        )
    )
    controller.a().onTrue(
        Commands.runOnce(
            { Elevator.nextSetpoint = Position.ScoreLow }
        )
    )

    /*  default commands   */

    Drivetrain.defaultCommand = Drivetrain.driveWithJoysticks (
        joystickLeft.hid,
        joystickRight.hid
    )

    Elevator.defaultCommand = Elevator.stow()

    Pivot.defaultCommand = Pivot.goToPivotPosition(Pivot.Position.Stowed)

//    Drivetrain.defaultCommand = Drivetrain.driveWithXboxController(controller)

    /* zeroing commands */

//    controller.x().onTrue(
//        Commands.sequence(
//            Commands.runOnce( { println("Zeroing Gyro.") } ),
//            Drivetrain.zeroGyro()
//        ).ignoringDisable(true)
//    )
//
//    controller.y().onTrue(
//        Commands.sequence(
//            Commands.runOnce( { println("Zeroing Gyro.") } ),
//            Drivetrain.zeroGyro(offset = Rotation2d.k180deg)
//        ).ignoringDisable(true)
//    )

    joystickLeft.button(8).onTrue(
        Commands.sequence(
            Commands.runOnce( { println("Zeroing Gyro.") } ),
            Drivetrain.zeroGyro()
        ).ignoringDisable(true)
    )

    joystickLeft.button(8).onTrue(
        Commands.sequence(
            Commands.runOnce( { println("Pre-match Zeroing.") } ),
            Drivetrain.zeroGyro(),
            Elevator.runHoming(),
            Pivot.setPivotAngle(0.0.degrees),
        ).ignoringDisable(true)
    )

    /* dev bindings */

    controllerDev.leftBumper().onTrue(
        Commands.runOnce(SignalLogger::start)
            .andThen(StatusLogger::start)
            .andThen(Commands.runOnce({println("Starting Logging")}))
    )
    controllerDev.rightBumper().onTrue(
        Commands.runOnce(SignalLogger::stop)
        .andThen(StatusLogger::stop)
        .andThen(Commands.runOnce({println("Stopping Logging")})
        )
    )

    controllerDev.y().whileTrue(Drivetrain.sysIdQuasistaticSpin(SysIdRoutine.Direction.kForward))
    controllerDev.a().whileTrue(Drivetrain.sysIdQuasistaticSpin(SysIdRoutine.Direction.kReverse))
    controllerDev.b().whileTrue(Drivetrain.sysIdDynamicSpin(SysIdRoutine.Direction.kForward))
    controllerDev.x().whileTrue(Drivetrain.sysIdDynamicSpin(SysIdRoutine.Direction.kReverse))

    controllerDev.povUp().whileTrue(Drivetrain.sysIdQuasistatic(SysIdRoutine.Direction.kForward))
    controllerDev.povDown().whileTrue(Drivetrain.sysIdQuasistatic(SysIdRoutine.Direction.kReverse))
    controllerDev.povRight().whileTrue(Drivetrain.sysIdDynamic(SysIdRoutine.Direction.kForward))
    controllerDev.povLeft().whileTrue(Drivetrain.sysIdDynamic(SysIdRoutine.Direction.kReverse))

    joystickDev.button(1).whileTrue(Drivetrain.calculateWheelRadius())

}