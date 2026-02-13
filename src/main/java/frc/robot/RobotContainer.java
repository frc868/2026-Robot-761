// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.ctre.phoenix6.SignalLogger;
import com.techhounds.houndutil.houndlog.LoggingManager;
import com.techhounds.houndutil.houndlog.annotations.Log;
import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.*;

public class RobotContainer {
  Music music = new Music();

  @Log(groups = "subsystems")
  Drivetrain drivetrain = new Drivetrain();
  @Log(groups = "subsystems")
  Shooter shooter = new Shooter(music);
  @Log(groups = "subsystems")
  Pivot pivot = new Pivot();
  @Log(groups = "subsystems")
  Intake intake = new Intake();
  @Log(groups = "subsystems")
  Arm arm = new Arm();

  public RobotContainer() {
    configureBindings();

    LoggingManager.getInstance().registerObject(this);
    DataLogManager.logNetworkTables(true);
    DriverStation.startDataLog(DataLogManager.getLog());
    DataLogManager.start();
    SignalLogger.enableAutoLogging(false);
  }

  private void configureBindings() {
    Controls.configureControlsShooterTesting(0, shooter, pivot, intake, arm);

  }

  public Command getAutonomousCommand() {
    return Commands.print("No autonomous command configured");
  }
}
