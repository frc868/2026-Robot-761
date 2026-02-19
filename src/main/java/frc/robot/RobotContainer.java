// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import java.io.IOException;

import com.ctre.phoenix6.SignalLogger;
import com.techhounds.houndutil.houndauto.AutoManager;
import com.techhounds.houndutil.houndlog.LoggingManager;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.SendableLog;
import org.json.simple.parser.ParseException;

import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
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
  Arm arm = new Arm();
  @Log(groups = "subsystems")
  Climber climber = new Climber();
  @Log(groups = "subsystems")
  AutoClimber autoClimber = new AutoClimber();
  @Log(groups = "subsystems")
  Intake intake = new Intake();
  @Log(groups = "subsystems")
  Hopper hopper = new Hopper();
  @Log(groups = "subsystems")
  Feeder feeder = new Feeder();

  @Log(groups = "subsystems")
  LEDs leds = new LEDs(drivetrain);
  @Log(groups = "subsystems")
  HoundBrian houndbrian = new HoundBrian(drivetrain, arm, pivot, climber, leds);

  @Log
  ShotCalculator shotCalculator = new ShotCalculator(drivetrain);

  @SendableLog
  CommandScheduler scheduler = CommandScheduler.getInstance();

  public RobotContainer() {
    configureBindings();
    configureAuto();

    LoggingManager.getInstance().registerObject(this);
    DataLogManager.logNetworkTables(true);
    DriverStation.startDataLog(DataLogManager.getLog());
    DataLogManager.start();
    SignalLogger.enableAutoLogging(false);
  }

  private void configureBindings() {
    // Controls.configureControls(0, drivetrain, shooter, pivot, arm, climber,
    // autoClimber, intake, hopper, feeder,
    // shotCalculator);
    // Controls.configureControls(0, drivetrain, shooter, pivot, arm, climber,
    // autoClimber, intake, hopper, feeder,
    // shotCalculator);
    Controls.configureControlsXbox(0, shooter, pivot, intake, arm);

  }

  public void configureAuto() {
    try {
      AutoManager.getInstance().addRoutine(
          Autos.Test(drivetrain, shooter, pivot, arm, climber, autoClimber, intake, hopper, feeder, shotCalculator));
      AutoManager.getInstance().addRoutine(
          Autos.HSCl(drivetrain, shooter, pivot, arm, climber, autoClimber, intake, hopper, feeder, shotCalculator));
      AutoManager.getInstance().addRoutine(
          Autos.SCr(drivetrain, shooter, pivot, arm, climber, autoClimber, intake, hopper, feeder, shotCalculator));
      AutoManager.getInstance().addRoutine(
          Autos.DSCr(drivetrain, shooter, pivot, arm, climber, autoClimber, intake, hopper, feeder, shotCalculator));

    } catch (IOException | ParseException e) {
      throw new RuntimeException("Could not create trajectories.");
    }
  }
}
