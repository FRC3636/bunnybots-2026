package com.frcteam3636.bunnybots26.subsystems.drivetrain

import com.frcteam3636.bunnybots26.subsystems.elevator.Elevator
import com.frcteam3636.bunnybots26.subsystems.elevator.Position
import com.frcteam3636.bunnybots26.subsystems.manipulator.Manipulator
import com.frcteam3636.bunnybots26.subsystems.pivot.Pivot
import com.frcteam3636.bunnybots26.subsystems.poseEstimator.PoseEstimator
import com.frcteam3636.bunnybots26.utils.autos.APTargetWithTolerance
import com.frcteam3636.bunnybots26.utils.autos.flipTarget
import com.frcteam3636.bunnybots26.utils.math.inches
import com.frcteam3636.bunnybots26.utils.math.meters
import com.frcteam3636.bunnybots26.utils.math.radians
import com.frcteam3636.bunnybots26.utils.math.seconds
import edu.wpi.first.math.geometry.Pose2d
import edu.wpi.first.math.geometry.Rotation2d
import edu.wpi.first.wpilibj.DriverStation
import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.Commands
import kotlin.jvm.optionals.getOrNull
import kotlin.math.PI

interface Auto {
    fun getPath(flipH: Boolean, flipV: Boolean): Command
}

object Test: Auto {
    override fun getPath(flipH: Boolean, flipV: Boolean): Command = Commands.sequence(
        Drivetrain.alignAndFlip(Targets.Start.target, flipH, flipV),
        Drivetrain.alignAndFlip(Targets.Target2.target, flipH, flipV),
        Drivetrain.alignAndFlip(Targets.Target3.target, flipH, flipV)
    )

    enum class Targets(val target: APTargetWithTolerance) {
        Start(APTargetWithTolerance(Pose2d(2.36365.meters, 4.0460.meters, Rotation2d(0.000.radians)))),
        Target2(APTargetWithTolerance(Pose2d(4.7803.meters, 3.3894.meters, Rotation2d(0.000.radians)))),
        Target3(APTargetWithTolerance(Pose2d(3.6381.meters, 5.2443.meters, Rotation2d(2.9394.radians))))
    }
}

object Cool: Auto {
    override fun getPath(flipH: Boolean, flipV: Boolean): Command = Commands.sequence(
        Drivetrain.alignAndFlip(Targets.Start.target, flipH, flipV),
        Drivetrain.alignAndFlip(Targets.Target2.target, flipH, flipV),
        Drivetrain.alignAndFlip(Targets.Target3.target, flipH, flipV),
        Drivetrain.alignAndFlip(Targets.Target4.target, flipH, flipV),
        Drivetrain.alignAndFlip(Targets.Target5.target, flipH, flipV),
        Drivetrain.alignAndFlip(Targets.Target6.target, flipH, flipV)
    )

    enum class Targets(val target: APTargetWithTolerance) {
        Start(APTargetWithTolerance(Pose2d(14.6194.meters, 6.0650.meters, Rotation2d(3.140.radians)))),
        Target2(APTargetWithTolerance(Pose2d(6.5142.meters, 6.5381.meters, Rotation2d((3.14-0.1988).radians)))),
        Target3(APTargetWithTolerance(Pose2d(4.4062.meters, 4.7026.meters, Rotation2d((0.3408+3.14).radians)))),
        Target4(APTargetWithTolerance(Pose2d(5.7135.meters, 1.3494.meters, Rotation2d((0.5842+3.14).radians)))),
        Target5(APTargetWithTolerance(Pose2d(8.1973.meters, 1.3135.meters, Rotation2d((1.7331+3.14).radians)))),
        Target6(APTargetWithTolerance(Pose2d(12.2662.meters, 1.9613.meters, Rotation2d((2.1584+3.14).radians))))
    }
}

fun autoScore(): Command = Commands.sequence(
    Commands.sequence(
        Commands.parallel(
            Manipulator.intake(),
            Drivetrain.alignToClosestPOI(32.inches),
        ),
        Commands.parallel(
            Manipulator.intake(),
            Pivot.goToPivotPosition(Pivot.Position.Score),
            Elevator.goToPosition(Position.ScoreHigh),
        ).withTimeout(1.seconds),
        Commands.parallel(
            Drivetrain.alignToClosestPOI(28.inches),
            Pivot.goToPivotPosition(Pivot.Position.Score),
            Elevator.goToPosition(Position.ScoreHigh),
            Manipulator.intake().withTimeout(1.seconds).andThen(
                Manipulator.outtake()
            )
        ).withTimeout(3.seconds),
        Commands.parallel(
            Drivetrain.alignToClosestPOI(32.inches),
            Elevator.goToPosition(Position.ScoreHigh),
        ).withTimeout(1.seconds),
        Elevator.stow().withTimeout(0.2.seconds),
    )
)

fun autoIntake(): Command = Commands.race(
    Commands.parallel(
        Pivot.goToPivotPosition(Pivot.Position.IntakeHigh),
        Elevator.goToPosition(Position.IntakeHigh),
        Manipulator.intake(),
    ),
    Drivetrain.autoIntake()
).withTimeout(2.seconds)

object ScoreTwo: Auto {
    override fun getPath(flipH: Boolean, flipV: Boolean): Command = Commands.sequence (
        resetOdom(Targets.Start.target, flipH, flipV),
        Drivetrain.alignAndFlip(Targets.Score.target, flipH, flipV),
        autoScore(),
        Drivetrain.alignAndFlip(Targets.Intake.target, flipH, flipV),
        autoIntake(),
        Commands.parallel(
            Manipulator.intake(),
            Commands.sequence(
                Drivetrain.alignAndFlip(Targets.Halfway.target, flipH, flipV),
                Drivetrain.alignAndFlip(Targets.Score.target, flipH, flipV)
            )
        ),
        autoScore(),q
    )

    enum class Targets(val target: APTargetWithTolerance) {
        Start(APTargetWithTolerance(Pose2d(10.05.meters, 7.48.meters, Rotation2d(0.radians)))),
        Score(APTargetWithTolerance(Pose2d(11.95.meters, 7.48.meters, Rotation2d(0.radians)))),
        Intake(APTargetWithTolerance(Pose2d(10.634.meters, 6.141.meters, Rotation2d(0.859.radians + PI.radians)))),
        Halfway(APTargetWithTolerance(Pose2d(10.598.meters, 6.987.meters, Rotation2d(1.831.radians + PI.radians)))),
    }
}

fun resetOdom(pose: APTargetWithTolerance, flipH: Boolean, flipV: Boolean): Command {
    val flipped = flipTarget(pose, flipH = flipH, flipV = flipV).reference
    val allianceBase = when (DriverStation.getAlliance().getOrNull()) {
        DriverStation.Alliance.Red -> Rotation2d.k180deg
        else -> Rotation2d.kZero
    }
    return Commands.sequence(
        PoseEstimator.resetPose(flipped),
        Drivetrain.zeroGyro(offset = flipped.rotation - allianceBase),
    )
}
