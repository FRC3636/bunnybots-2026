package com.frcteam3636.bunnybots26

import com.frcteam3636.bunnybots26.subsystems.poseEstimator.PoseEstimator
import edu.wpi.first.wpilibj.DriverStation
import edu.wpi.first.wpilibj.Preferences
import edu.wpi.first.wpilibj.smartdashboard.Field2d
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard
import edu.wpi.first.wpilibj2.command.Subsystem

object Dashboard : Subsystem {
    val autoChooser = SendableChooser<AutoModes>().apply {
        setDefaultOption(AutoModes.None.autoName, AutoModes.None)
        for (autoMode in AutoModes.entries) {
            if (autoMode == AutoModes.None) continue
            if (DriverStation.isFMSAttached() && autoMode.developerAuto) continue
            if (autoMode.developerAuto && !Preferences.getBoolean("DeveloperMode", false)) continue
            addOption(autoMode.autoName, autoMode)
        }
    }

    override fun register() {
        super.register()

        SmartDashboard.putData("Auto Chooser", autoChooser)
        SmartDashboard.putData("Field", field)
    }
    val field = Field2d()

    override fun periodic() {
        field.robotPose = PoseEstimator.inputs.estimatedPose
        field.getObject("Cones").poses = PoseEstimator.photonVisionInputs.targets.map { it.pose.toPose2d() }

        SmartDashboard.putData("Field", field)
    }

    enum class AutoModes(val autoName: String, val developerAuto: Boolean = false) {
        None("None"),
        Test("Test"),
        Cool("Cool"),
        ScoreTwoRight("Score Two (Right)"),
        ScoreTwoLeft("Score Two (Left)"),
    }
}