package com.frcteam3636.bunnybots26.robot

import com.frcteam3636.bunnybots26.subsystems.drivetrain.Drivetrain
import com.frcteam3636.bunnybots26.subsystems.elevator.Elevator
import com.frcteam3636.bunnybots26.subsystems.elevator.Position
import com.frcteam3636.bunnybots26.subsystems.manipulator.Manipulator
import com.frcteam3636.bunnybots26.subsystems.pivot.Pivot
import com.frcteam3636.bunnybots26.utils.math.degrees
import com.frcteam3636.bunnybots26.utils.math.inches
import edu.wpi.first.wpilibj2.command.Commands
import edu.wpi.first.wpilibj2.command.button.CommandJoystick
import edu.wpi.first.wpilibj2.command.button.CommandXboxController

val joystickLeft = CommandJoystick(0)
val joystickRight = CommandJoystick(1)
val controller = CommandXboxController(2)

//@Suppress("unused")
//val joystickDev = CommandJoystick(3)

//@Suppress("unused")
//val controllerDev = CommandXboxController(4)

fun configureBindings() {

    /* main bindings */

    joystickLeft.button(1).whileTrue(
        Drivetrain.alignToClosestPOI(28.inches)
    )

//    joystickLeft.button(1).whileTrue(
//        Drivetrain.alignToClosestPOIObjectDetected()
//    )
//    joystickLeft.button(2).whileTrue(
//        Drivetrain.autoIntake()
//    )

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

    controller.leftBumper().whileTrue(
        Commands.parallel(
            Manipulator.intake(),
            Pivot.goToPivotPosition(Pivot.Position.IntakeLow),
            Elevator.goToPosition(Position.IntakeLow),
        )
    )

    controller.rightTrigger().whileTrue(
        Commands.parallel(
            Manipulator.pullIn(),
            Elevator.goToPosition(Position.ScoreHigh),
            Pivot.goToPivotPosition(Pivot.Position.Score)
        )
    )

    controller.rightBumper().whileTrue(
        Commands.parallel(
            Manipulator.intake(),
            Elevator.goToPosition(Position.Knock),
            Pivot.goToPivotPosition(Pivot.Position.Knock)
        )
    )

    controller.povUp().onTrue(Elevator.increaseOffset())
    controller.povDown().onTrue(Elevator.decreaseOffset())
    controller.a().whileTrue(Commands.runEnd({
        Pivot.offset = controller.leftX.degrees * 30.0
    }, {
        Pivot.offset = 0.degrees
    }))

    /*  default commands   */

    Drivetrain.defaultCommand = Drivetrain.driveWithJoysticks (
        joystickLeft.hid,
        joystickRight.hid
    )

    Elevator.defaultCommand = Elevator.stow()

    Pivot.defaultCommand = Pivot.goToPivotPosition(Pivot.Position.Stowed)

    Manipulator.defaultCommand = Manipulator.hold()

    /* zeroing commands */

    joystickRight.button(8).onTrue(
        Commands.sequence(
            Commands.runOnce( { println("Zeroing Gyro.") } ),
            Drivetrain.zeroGyro()
        ).ignoringDisable(true)
    )

    joystickLeft.button(8).onTrue(
        Commands.sequence(
            Commands.runOnce( { println("Pre-match Zeroing.") } ),
            Drivetrain.zeroGyro(),
            Elevator.zero(),
            Pivot.setPivotAngle(0.0.degrees),
        ).ignoringDisable(true)
    )

    /* dev bindings */

//    controllerDev.leftBumper().onTrue(
//        Commands.runOnce(SignalLogger::start)
//            .andThen(StatusLogger::start)
//            .andThen(Commands.runOnce({println("Starting Logging")}))
//    )
//    controllerDev.rightBumper().onTrue(
//        Commands.runOnce(SignalLogger::stop)
//        .andThen(StatusLogger::stop)
//        .andThen(Commands.runOnce({println("Stopping Logging")})
//        )
//    )
//
//    controllerDev.y().whileTrue(Drivetrain.sysIdQuasistaticSpin(SysIdRoutine.Direction.kForward))
//    controllerDev.a().whileTrue(Drivetrain.sysIdQuasistaticSpin(SysIdRoutine.Direction.kReverse))
//    controllerDev.b().whileTrue(Drivetrain.sysIdDynamicSpin(SysIdRoutine.Direction.kForward))
//    controllerDev.x().whileTrue(Drivetrain.sysIdDynamicSpin(SysIdRoutine.Direction.kReverse))
//
//    controllerDev.povUp().whileTrue(Drivetrain.sysIdQuasistatic(SysIdRoutine.Direction.kForward))
//    controllerDev.povDown().whileTrue(Drivetrain.sysIdQuasistatic(SysIdRoutine.Direction.kReverse))
//    controllerDev.povRight().whileTrue(Drivetrain.sysIdDynamic(SysIdRoutine.Direction.kForward))
//    controllerDev.povLeft().whileTrue(Drivetrain.sysIdDynamic(SysIdRoutine.Direction.kReverse))
//
//    joystickDev.button(1).whileTrue(Drivetrain.calculateWheelRadius())

}