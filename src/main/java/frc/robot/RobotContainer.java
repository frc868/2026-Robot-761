// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import java.io.IOException;

import org.json.simple.parser.ParseException;

import com.ctre.phoenix6.SignalLogger;
import com.techhounds.houndutil.houndauto.AutoManager;
import com.techhounds.houndutil.houndlog.LoggingManager;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.SendableLog;

import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.subsystems.*;

public class RobotContainer {

  Music music = new Music();
  @Log(groups = "subsystems")
  Drivetrain drivetrain = new Drivetrain();
  @Log(groups = "subsystems")
  Shooter shooter = new Shooter(music);
  @Log(groups = "subsystems")
  Pivot pivot = new Pivot(music);
  @Log(groups = "subsystems")
  Arm arm = new Arm(music);
  @Log(groups = "subsystems")
  Intake intake = new Intake(music);
  @Log(groups = "subsystems")
  Hopper hopper = new Hopper(music);
  @Log(groups = "subsystems")
  Feeder feeder = new Feeder(music);

  @Log(groups = "subsystems")
  LEDs leds = new LEDs(drivetrain);
  @Log(groups = "subsystems")
  HoundBrian houndbrian = new HoundBrian(drivetrain, arm, pivot, leds);
  @Log(groups = "subsystems")
  Vision vision = new Vision();
  @Log
  MatchTimer matchTimer = new MatchTimer();

  @Log
  Superstructure superstructure = new Superstructure(drivetrain, shooter, arm, pivot, intake, hopper, feeder);

  @SendableLog
  CommandScheduler scheduler = CommandScheduler.getInstance();

  public RobotContainer() {
    configureBindings();
    configureAuto();

    LoggingManager.getInstance().registerObject(this);
    DataLogManager.logNetworkTables(true);
    DriverStation.startDataLog(DataLogManager.getLog());
    DataLogManager.start();
    SignalLogger.enableAutoLogging(true);
    vision.setSimPoseSupplier(drivetrain.drivetrain::getSimPose);
    vision.setPoseEstimator(drivetrain.drivetrain.getPoseEstimator());
    vision.setChassisSpeedsSupplier(drivetrain.drivetrain::getChassisSpeeds);
    vision.setHeadingSupplier(drivetrain.drivetrain::getRotation);
    vision.setVisionMeasurementConsumer(drivetrain.drivetrain::addVisionMeasurement);
    vision.setPreciseVisionMeasurementConsumer(drivetrain.drivetrain::addPreciseVisionMeasurement);

  }

  private void configureBindings() {
    if (RobotBase.isReal()) {
      Controls.configureControls(
          0, drivetrain, shooter, pivot, arm, intake, hopper, feeder, music, superstructure);
    } else {
      Controls.configureControlsSim(
          0, drivetrain, shooter, pivot, arm, intake, hopper, feeder, music, superstructure);
    }

    // Controls.configureControlsXbox(
    //     1, drivetrain, shooter, pivot, arm, intake, hopper, feeder, music, superstructure);
  }

  public void configureAuto() {
    try {
      AutoManager.getInstance()
          .addRoutine(Autos.RightNeutral2x(drivetrain, shooter, pivot, arm, intake, hopper, feeder, superstructure));
      AutoManager.getInstance()
          .addRoutine(Autos.StaticShoot(drivetrain, shooter, pivot, arm, intake, hopper, feeder, superstructure));
      AutoManager.getInstance()
          .addRoutine(Autos.LeftNeutral2x(drivetrain, shooter, pivot, arm, intake, hopper, feeder, superstructure));
      // AutoManager.getInstance()
      //     .addRoutine(Autos.DepotNeutral(drivetrain, shooter, pivot, arm, intake, hopper, feeder, superstructure));
      AutoManager.getInstance()
          .addRoutine(Autos.NeutralDepot(drivetrain, shooter, pivot, arm, intake, hopper, feeder, superstructure));
      AutoManager.getInstance().addRoutine(
          Autos.LeftNeutral2xDelay(drivetrain, shooter, pivot, arm, intake, hopper, feeder, superstructure));
      AutoManager.getInstance().addRoutine(
          Autos.DelayNeutralTrench(drivetrain, shooter, pivot, arm, intake, hopper, feeder, superstructure));
      AutoManager.getInstance()
          .addRoutine(Autos.FollowTurret(drivetrain, shooter, pivot, arm, intake, hopper, feeder, superstructure));
      AutoManager.getInstance()
          .addRoutine(Autos.SingleSwipe(drivetrain, shooter, pivot, arm, intake, hopper, feeder, superstructure));

    } catch (IOException | ParseException e) {
      throw new RuntimeException("Could not create trajectories.");
    }
  }
}
