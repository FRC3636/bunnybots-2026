package com.frcteam3636.bunnybots26.subsystems.drivetrain

import com.ctre.phoenix6.BaseStatusSignal
import com.ctre.phoenix6.SignalLogger
import com.frcteam3636.bunnybots26.CTREDeviceId
import com.frcteam3636.bunnybots26.robot.Robot
import com.frcteam3636.bunnybots26.robot.Robot.Model
import com.frcteam3636.bunnybots26.subsystems.drivetrain.Drivetrain.Constants.BRAKE_POSITION
import com.frcteam3636.bunnybots26.subsystems.drivetrain.Drivetrain.Constants.DRIVE_BASE_RADIUS
import com.frcteam3636.bunnybots26.subsystems.drivetrain.Drivetrain.Constants.MODULE_POSITIONS
import com.frcteam3636.bunnybots26.subsystems.elevator.Elevator
import com.frcteam3636.bunnybots26.subsystems.objectPoseEstimator.PhotonObjectPoseProvider
import com.frcteam3636.bunnybots26.subsystems.objectPoseEstimator.TargetType
import com.frcteam3636.bunnybots26.subsystems.poseEstimator.PoseEstimator
import com.frcteam3636.bunnybots26.utils.autos.APTargetWithTolerance
import com.frcteam3636.bunnybots26.utils.autos.flipTargetHorizontal
import com.frcteam3636.bunnybots26.utils.autos.flipTargetVertical
import com.frcteam3636.bunnybots26.utils.fieldRelativeTranslation2d
import com.frcteam3636.bunnybots26.utils.math.*
import com.frcteam3636.bunnybots26.utils.swerve.Corner
import com.frcteam3636.bunnybots26.utils.swerve.DrivetrainCorner
import com.frcteam3636.bunnybots26.utils.swerve.PerCorner
import com.frcteam3636.bunnybots26.utils.swerve.translation2dPerSecond
import com.frcteam3636.bunnybots26.utils.translation2d
import com.therekrab.autopilot.APConstraints
import com.therekrab.autopilot.APProfile
import com.therekrab.autopilot.APTarget
import com.therekrab.autopilot.Autopilot
import edu.wpi.first.math.MathUtil
import edu.wpi.first.math.filter.SlewRateLimiter
import edu.wpi.first.math.geometry.Pose2d
import edu.wpi.first.math.geometry.Rotation2d
import edu.wpi.first.math.geometry.Translation2d
import edu.wpi.first.math.kinematics.ChassisSpeeds
import edu.wpi.first.math.kinematics.SwerveModuleState
import edu.wpi.first.units.measure.Distance
import edu.wpi.first.wpilibj.Joystick
import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.Commands
import edu.wpi.first.wpilibj2.command.Subsystem
import edu.wpi.first.wpilibj2.command.button.CommandXboxController
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine
import org.littletonrobotics.junction.Logger
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.hypot

object Drivetrain : Subsystem {
    private val io =
        when (Robot.model) {
            Model.SIMULATION -> DrivetrainIOSim(
                gyro = TODO(),
                modules = TODO(),
                kinematics = TODO(),
                odometryPositions = TODO(),
                odometryTimestamps = TODO(),
                odometryYawPositions = TODO(),
                validTimestamps = TODO(),
                signals = TODO()
            )
            Model.COMPETITION ->
                DrivetrainIOReal(
                    MODULE_POSITIONS.zip(Constants.MODULE_CAN_IDS).mapWithCorner { (corner, ids), driveCorner ->
                        val (driveId, turnId, encoderId) = ids
                        Mk5nSwerveModule(
                            DrivingTalon(
                                driveId,
                                inverted = when (driveCorner) {
                                    DrivetrainCorner.FRONT_LEFT -> true
                                    DrivetrainCorner.FRONT_RIGHT -> false
                                    DrivetrainCorner.BACK_LEFT -> true
                                    DrivetrainCorner.BACK_RIGHT -> false
                                }
                            ),
                            TurningTalon(turnId, encoderId, corner.magnetOffset),
                            corner.position.rotation
                        )
                    }
                )
        }

    val inputs = LoggedDrivetrainInputs()

    val signals: Array<BaseStatusSignal>
        get() = io.signals

    override fun periodic() {
        io.updateInputs(inputs)

        Logger.processInputs("Drivetrain/Inputs", inputs)
        Logger.recordOutput("Drivetrain/DesiredSpeeds", io.getDesiredSpeeds())
        Logger.recordOutput("Drivetrain/DesiredStates", *io.getDesiredStates().toTypedArray())
    }

    @Suppress("unused")
    fun driveWithJoysticks(translationJoystick: Joystick, rotationJoystick: Joystick): Command =
        run {
            // Directly accessing Joystick.x/y gives inverted values - use a Translation2d instead.
            io.drive(
                translationJoystick.fieldRelativeTranslation2d,
                rotationJoystick.translation2d
            )
        }

    @Suppress("unused")
    fun driveWithXboxController(controller: CommandXboxController): Command = run {
        val translationInput = Translation2d(controller.leftY, controller.leftX)
        val rotationInput = Translation2d(-controller.rightY, -controller.rightX)

        io.drive(translationInput, rotationInput)
    }

    @Suppress("unused")
    fun driveWithNintendoController(controller: CommandXboxController): Command = run {
        val translationInput = Translation2d(controller.leftY, controller.leftX)
        val rotationInput = Translation2d(controller.getRawAxis(3), controller.getRawAxis(2))

        io.drive(translationInput, rotationInput)
    }

    fun zeroGyro(isReversed: Boolean = false, offset: Rotation2d = Rotation2d.kZero): Command = Commands.runOnce(
        { io.zeroGyro(isReversed, offset) }
    )

    fun stop(): Command = Commands.run(
        { io.stop() }
    )


    val autoPilotConstraints: APConstraints =
        APConstraints()
            .withVelocity(6.0) // slow constants for testing (very slow)
            .withAcceleration(15.0)
            .withJerk(100.0)

    val autoPilotProfile: APProfile =
        APProfile(autoPilotConstraints)
//            .withErrorXY(10.centimeters) // This could be misleading because in alignWithAutopilot we override the value with the target's tolerance
            .withErrorTheta(5.degrees)
//            .withBeelineRadius(10.centimeters)

    var autoPilot = Autopilot(autoPilotProfile)

    val autoPilotRotationPID = PIDController(PIDGains(2.0, 0.0, 0.05)).apply { enableContinuousInput(0.0, TAU) }


    fun alignWithAutopilot(target: APTargetWithTolerance): Command = Commands.defer({
        Commands.run({
            val velocityVector = inputs.chassisSpeedsField.translation2dPerSecond.toVector()
            val vectorToTarget = (PoseEstimator.inputs.estimatedPose.translation - target.reference.translation).toVector()
            val offset = target.reference.translation - PoseEstimator.inputs.estimatedPose.translation // for logging
            // If we are moving away from the target, stop the robot immediately
            val movingAway = vectorToTarget.dot(velocityVector) <= 0
            val chassisSpeedsForAutopilot = when (movingAway) {
                true -> ChassisSpeeds(0.0, 0.0, inputs.chassisSpeeds.omegaRadiansPerSecond)
                else -> inputs.chassisSpeeds
            }
            autoPilot = Autopilot(autoPilotProfile.withErrorXY(target.tolerance))
            val output = autoPilot.calculate(PoseEstimator.inputs.estimatedPose, chassisSpeedsForAutopilot, target)
            val rotationOutput =
                autoPilotRotationPID.calculate(
                    PoseEstimator.inputs.thylakoid.radians,
                    output.targetAngle.radians
                )
            io.setDesiredSpeeds(
                ChassisSpeeds.fromFieldRelativeSpeeds(
                    output.vx,
                    output.vy,
                    rotationOutput.radiansPerSecond,
                    PoseEstimator.inputs.thylakoid
                )
            )
            Logger.recordOutput("Drivetrain/Auto/OffsetNorm", offset.norm)
            Logger.recordOutput("Drivetrain/Auto/EstimatedPose", PoseEstimator.inputs.estimatedPose)
            Logger.recordOutput("Drivetrain/Auto/Output", output)
            Logger.recordOutput("Drivetrain/Auto/RotationOutput", rotationOutput)
            Logger.recordOutput("Drivetrain/Auto/Target", target.reference)
            Logger.recordOutput("Drivetrain/Auto/TargetEndVelocity", target.velocity)
        })
            .until { autoPilot.atTarget(PoseEstimator.inputs.estimatedPose, target) }
            .finallyDo { -> io.setDesiredStates(BRAKE_POSITION) }
    }, emptySet())

    fun autoAlignDistanceAway(targetPose: Translation2d, distance: Distance): Command = Commands.defer({
        val currentPose = PoseEstimator.inputs.estimatedPose
        val robotToTarget = targetPose - currentPose.translation
        val currentDistance = robotToTarget.norm
        val unitToTarget = when {
            currentDistance< 0.01 -> Translation2d(currentPose.rotation.cos, currentPose.rotation.sin)
            else -> robotToTarget / currentDistance
        }
        val endTranslation = targetPose - unitToTarget * distance.inMeters()
        val endRotation = unitToTarget.angle
        alignWithAutopilot (
            APTargetWithTolerance (
                Pose2d(endTranslation, Rotation2d(endRotation.radians))
            ).apply { tolerance = 2.centimeters }
        )
    }, emptySet())

    fun alignToClosestPOI(distance: Distance): Command = Commands.defer({
        val currentTranslation = PoseEstimator.inputs.estimatedPose.translation
        val closest = Constants.POIS.getNearest(currentTranslation)
        autoAlignDistanceAway(closest.translation, distance)
    }, emptySet())

    fun alignToClosestPOIObjectDetected(): Command = Commands.defer({
        val distance = Elevator.nextSetpoint.getDistanceForward()
        val towers = PoseEstimator.photonVisionInputs.targets.filter { it.pose.z >= 15.inches.inMeters() } // .filter { TargetType.isConeTower(it.type) }
        val alignTarget = towers.minByOrNull { PoseEstimator.inputs.estimatedPose.translation.getDistance(it.pose.translation.toTranslation2d()) }
        when (alignTarget) {
            null -> alignToClosestPOI(distance)
            else -> autoAlignDistanceAway(alignTarget.pose.translation.toTranslation2d(), distance)
        }
    }, emptySet())

    fun autoIntake(): Command = Commands.defer({

        val distance = 2.inches

        val cones = PoseEstimator.photonVisionInputs.targets.filter { TargetType.isAllianceTarget(it.type) }
        val alignTarget = cones.minByOrNull { PoseEstimator.inputs.estimatedPose.translation.getDistance(it.pose.translation.toTranslation2d()) }
        when (alignTarget) {
            null -> stop()
            else -> autoAlignDistanceAway(alignTarget.pose.translation.toTranslation2d(), distance)
        }
    }, emptySet())

    fun alignAndFlip(target: APTarget, flipH: Boolean, flipV: Boolean): Command {
        var transformedTarget = target
        if (flipH) transformedTarget = flipTargetHorizontal(transformedTarget)
        if (flipV) transformedTarget = flipTargetVertical(transformedTarget)
        return alignWithAutopilot(APTargetWithTolerance(transformedTarget.reference))
    }


    val odometryPositions get() = io.odometryPositions
    val odometryTimestamps get() = io.odometryTimestamps
    val odometryYawPositions get() = io.odometryYawPositions
    val validTimestamps get() = io.validTimestamps
    val kinematics get() = io.kinematics


    private val limiter = SlewRateLimiter(0.05)
    private var wheelRadiusModuleStates = DoubleArray(4)
    private var wheelRadiusLastAngle = Rotation2d.kZero
    private var wheelRadiusGyroDelta = 0.0

    @Suppress("unused")
    fun calculateWheelRadius(): Command =
        Commands.parallel(
            Commands.sequence(
                Commands.runOnce({ limiter.reset(0.0) }),
                run {
                    val speed = limiter.calculate(0.25)
                    io.driveWithoutDeadband(Translation2d.kZero, Translation2d(0.0, speed))
                }
            ),
            Commands.sequence(
                // Wait for modules to orient
                Commands.waitSeconds(1.0),
                Commands.runOnce({
                    Logger.recordOutput(
                        "Drivetrain/WheelCalculator/Running",
                        true
                    )
                    val modules = io.modules.toTypedArray()
                    for (i in 0..3) {
                        wheelRadiusModuleStates[i] =
                            modules[i].angularDrivePosition.inRadians()
                    }
                    wheelRadiusLastAngle = inputs.gyroRotation
                    wheelRadiusGyroDelta = 0.0
                }),
                Commands.run({
                    val rotation = inputs.gyroRotation
                    wheelRadiusGyroDelta +=
                        abs(rotation.minus(wheelRadiusLastAngle).radians)
                    wheelRadiusLastAngle = rotation
                    Logger.recordOutput(
                        "Drivetrain/WheelCalculator/Gyro Delta",
                        wheelRadiusGyroDelta
                    )
                })
                    .finallyDo { ->
                        var wheelDelta = 0.0
                        // Someone give me a better way to do this
                        for (i in 0..3) {
                            wheelDelta +=
                                abs(
                                    io.modules.toTypedArray()[i]
                                        .angularDrivePosition
                                        .inRadians() -
                                            wheelRadiusModuleStates[i]
                                ) / 4.0
                        }

                        Logger.recordOutput(
                            "Drivetrain/WheelCalculator/InitialPosition",
                            wheelRadiusModuleStates
                        )
                        Logger.recordOutput(
                            "Drivetrain/WheelCalculator/FinalPosition",
                            io.modules
                                .map { it.angularDrivePosition.inRadians() }
                                .toDoubleArray() // AKit doesn't accept
                            // united arrays?
                        )

                        val wheelRadius =
                            ((wheelRadiusGyroDelta * DRIVE_BASE_RADIUS) /
                                    wheelDelta)
                        Logger.recordOutput(
                            "Drivetrain/WheelCalculator/WheelDelta",
                            wheelDelta
                        )
                        Logger.recordOutput(
                            "Drivetrain/WheelCalculator/CalibratedRadius",
                            wheelRadius.meters
                        )
                        Logger.recordOutput(
                            "Drivetrain/WheelCalculator/Running",
                            false
                        )
                    }
            )
        )

    var sysID =
        SysIdRoutine(
            SysIdRoutine.Config(null, null, null) {
                SignalLogger.writeString("state", it.toString())
            },
            SysIdRoutine.Mechanism(
                io::runCharacterization,
                null,
                this,
            )
        )

    @Suppress("unused")
    fun sysIdQuasistatic(direction: SysIdRoutine.Direction) =
        run { io.runCharacterization(0.volts, shouldStraight = true) }
            .withTimeout(2.0)
            .andThen(sysID.quasistatic(direction))!!

    @Suppress("unused")
    fun sysIdDynamic(direction: SysIdRoutine.Direction) =
        run { io.runCharacterization(0.volts, shouldStraight = true) }
            .withTimeout(2.0)
            .andThen(sysID.dynamic(direction))!!

    @Suppress("unused")
    fun sysIdQuasistaticSpin(direction: SysIdRoutine.Direction) =
        run { io.runCharacterization(0.volts, shouldSpin = true) }
            .withTimeout(2.0)
            .andThen(sysID.quasistatic(direction))!!

    @Suppress("unused")
    fun sysIdDynamicSpin(direction: SysIdRoutine.Direction) =
        run { io.runCharacterization(0.volts, shouldSpin = true) }
            .withTimeout(2.0)
            .andThen(sysID.dynamic(direction))!!

    @Suppress("unused")
    object Constants {
        /** Unit: Percent of max robot speed */
        const val TRANSLATION_SENSITIVITY = 1.0

        /** Unit: Rotations per second */
        const val ROTATION_SENSITIVITY = 1.0

        const val JOYSTICK_DEADBAND = 0.1

        val FRONT_LEFT_CONSTANTS = TunerConstants.FrontLeft!!
        val FRONT_RIGHT_CONSTANTS = TunerConstants.FrontRight!!
        val BACK_RIGHT_CONSTANTS = TunerConstants.BackRight!!
        val BACK_LEFT_CONSTANTS = TunerConstants.BackLeft!!

        val FRONT_LEFT_MAGNET_OFFSET = FRONT_LEFT_CONSTANTS.EncoderOffset
        val FRONT_RIGHT_MAGNET_OFFSET = FRONT_RIGHT_CONSTANTS.EncoderOffset
        val BACK_RIGHT_MAGNET_OFFSET = BACK_RIGHT_CONSTANTS.EncoderOffset
        val BACK_LEFT_MAGNET_OFFSET = BACK_LEFT_CONSTANTS.EncoderOffset

        val MODULE_POSITIONS = PerCorner(
            frontLeft =
                Corner(Pose2d(Translation2d(FRONT_LEFT_CONSTANTS.LocationX, FRONT_LEFT_CONSTANTS.LocationY), Rotation2d.k180deg), FRONT_LEFT_MAGNET_OFFSET),
            frontRight =
                Corner(Pose2d(Translation2d(FRONT_RIGHT_CONSTANTS.LocationX, FRONT_RIGHT_CONSTANTS.LocationY), Rotation2d.k180deg), FRONT_RIGHT_MAGNET_OFFSET),
            backLeft =
                Corner(Pose2d(Translation2d(BACK_LEFT_CONSTANTS.LocationX, BACK_LEFT_CONSTANTS.LocationY), Rotation2d.k180deg), BACK_LEFT_MAGNET_OFFSET),
            backRight =
                Corner(Pose2d(Translation2d(BACK_RIGHT_CONSTANTS.LocationX, BACK_RIGHT_CONSTANTS.LocationY), Rotation2d.k180deg), BACK_RIGHT_MAGNET_OFFSET),
        )

        val MODULE_CAN_IDS = PerCorner(
            frontLeft =
                Triple(CTREDeviceId.FrontLeftDrivingMotor, CTREDeviceId.FrontLeftTurningMotor, CTREDeviceId.FrontLeftTurningEncoder),
            frontRight =
                Triple(CTREDeviceId.FrontRightDrivingMotor, CTREDeviceId.FrontRightTurningMotor, CTREDeviceId.FrontRightTurningEncoder),
            backLeft =
                Triple(CTREDeviceId.BackLeftDrivingMotor, CTREDeviceId.BackLeftTurningMotor, CTREDeviceId.BackLeftTurningEncoder),
            backRight =
                Triple(CTREDeviceId.BackRightDrivingMotor, CTREDeviceId.BackRightTurningMotor, CTREDeviceId.BackRightTurningEncoder),
        )

        val ROBOT_LENGTH = 25.5.inches
        val ROBOT_WIDTH = 25.5.inches
        val BUMPER_WIDTH = 30.inches
        val BUMPER_LENGTH = 30.inches
        val DRIVE_BASE_RADIUS =
            hypot(MODULE_POSITIONS.frontLeft.position.x, MODULE_POSITIONS.frontLeft.position.y)

        const val WHEEL_COF = 2.255

        val FREE_SPEED = TunerConstants.kSpeedAt12Volts

        val BRAKE_POSITION =
            MODULE_POSITIONS.map { module -> SwerveModuleState(0.0, module.position.translation.angle) }

        val ALIGN_TARGET = APTargetWithTolerance(
            Pose2d(Translation2d(15.meters, 3.98.meters), Rotation2d.kZero)
        )

        enum class POIS(val translation: Translation2d) {
            BLUE_CENTER(Translation2d(1.042.meters, 3.999.meters)), // tag id 1
            BLUE_TOP(Translation2d(3.775.meters, 0.455.meters)), // id 2
            MID_TOP(Translation2d(8.269.meters, 0.452.meters)), // id 3
            RED_TOP(Translation2d(12.918.meters, 0.457.meters)), // id 4
            RED_CENTER(Translation2d(15.662.meters, 4.010.meters)), // id 5
            RED_BOTTOM(Translation2d(12.920.meters, 7.562.meters)), // id 6
            MID_BOTTOM(Translation2d(8.350.meters, 7.560.meters)), // id 7
            BLUE_BOTTOM(Translation2d(3.782.meters, 7.556.meters)); // id 8

            companion object {
                fun getNearest(robotTranslation: Translation2d): POIS =
                    POIS.entries.minBy { robotTranslation.getDistance(it.translation) }

                fun getNearestWithinFov(robotPose: Pose2d): POIS? {
                    val robotAngle = robotPose.rotation.radians
                    val fovOffset = PhotonObjectPoseProvider.FOV.inRadians() / 2.0
                    return POIS.entries.filter {
                        val angleToPose = atan2(it.translation.y - robotPose.y, it.translation.x - robotPose.x)
                        val deltaAngle = MathUtil.angleModulus(angleToPose - robotAngle)
                        abs(deltaAngle) < fovOffset
                    }.minByOrNull { robotPose.translation.getDistance(it.translation) }
                }
            }
        }
    }
}