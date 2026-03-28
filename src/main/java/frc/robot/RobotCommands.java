package frc.robot;

import static frc.robot.subsystems.ShotCalculator.Constants.HUB_POSE;

import com.techhounds.houndutil.houndlib.Utils;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.*;

public class RobotCommands {

    RobotCommands(Drivetrain drivetrain, Shooter shooter, Arm arm, Pivot pivot, Intake intake, Hopper hopper, Feeder feeder) {

    }
    /**
     * Rotates drivetrain to 0 or 180 to optimize the drivetrain aligning to go
     * under the trench
     * 
     * @param drivetrain
     * @return Angle
     */
    public static Command alignTrenchCommand(Drivetrain drivetrain) {
        return drivetrain.controlledRotateCommand(() -> {
            // double rotation = drivetrain.drivetrain.getRotation().getDegrees();
            double rotation = drivetrain.drivetrain.getRawYaw().in(Units.Degrees);

            double target = (-90.0 < rotation && rotation < 90.0) ? 180.0 : 0.0;

            // System.out.println("Rot: " + rotation + " -> Target: " + target);

            return Units.Degrees.of(target);
        });
    }

    /**
     * Runs subsystems to shoot from a static position
     * 
     * @param shooter
     * @param feeder
     * @param hopper
     * @param intake
     * @param arm
     * @return
     */
    public static Command shootSequenceCommand(Shooter shooter, Feeder feeder, Hopper hopper, Intake intake,
            Arm arm) {
        return Commands.parallel(
                shooter.spinAtVelocityCommand(() -> Shooter.Constants.NORMAL_SPEED),
                intake.runRollersCommand(),
                feeder.setOverridenSpeedCommand(() -> 0.5),
                RobotCommands.runHopperCommand(hopper).withTimeout(1.0).repeatedly(),
                RobotCommands.bobIntakeCommand(arm).withTimeout(1.55).repeatedly());

    }

    public static Command runHopperCommand(Hopper hopper) {
        return Commands.sequence(
                hopper.setVoltageCommand(() -> Units.Volts.of(3))
                        .withTimeout(0.9),

                hopper.setVoltageCommand(() -> Units.Volts.of(3))
                        .withTimeout(0.1)
                        .repeatedly());
    }

    public static Command bobIntakeCommand(Arm arm) {
        return Commands.sequence(
                arm.setVoltageCommand(() -> Units.Volts.of(6))
                        .withTimeout(0.55), // old .35

                arm.setVoltageCommand(() -> Units.Volts.of(-0.1 * 12))
                        .withTimeout(0.6),

                arm.setVoltageCommand(() -> Units.Volts.of(0))
                        .withTimeout(0.4)
                        .repeatedly());
    }

    public static Pose2d alignStaticShoot(Drivetrain drivetrain) {

        boolean isRed = Utils.shouldFlipValueToRed();

        Pose2d pose1 = isRed ? Constants.RED_LEFT : Constants.BLUE_LEFT;
        Pose2d pose2 = isRed ? Constants.RED_RIGHT : Constants.BLUE_RIGHT;
        Pose2d currentPose = drivetrain.drivetrain.getPose();

        double distToPose1 = currentPose.getTranslation().getDistance(pose1.getTranslation());
        double distToPose2 = currentPose.getTranslation().getDistance(pose2.getTranslation());

        Pose2d chosenPose = (distToPose1 <= distToPose2) ? pose1 : pose2;

        return chosenPose;
    }

    public static Pose2d getClosestPointOnShootingArc(Pose2d robotPose) {
        // Convert hub pose to 2D

        Pose3d hubPose = Utils.shouldFlipValueToRed()
                ? Constants.FIELD_CONSTANTS.RED_HUB_POSE
                : Constants.FIELD_CONSTANTS.BLUE_HUB_POSE;

        Translation2d hub = new Translation2d(
                hubPose.getX(),
                hubPose.getY());

        // Use one of your preset points to define the radius
        Translation2d referencePoint = Utils.shouldFlipValueToRed()
                ? Constants.RED_RIGHT_BASE.getTranslation()
                : Constants.BLUE_RIGHT.getTranslation();

        double radius = hub.getDistance(referencePoint);
        // Vector from hub to robot
        Translation2d robotToHub = robotPose.getTranslation().minus(hub);

        // Normalize and scale to arc radius
        Translation2d projected = robotToHub
                .div(robotToHub.getNorm()) // normalize
                .times(radius) // scale to arc
                .plus(hub); // move back to field coords

        // Make robot face the hub
        Rotation2d heading = hub.minus(projected).getAngle();

        return new Pose2d(projected, heading);
    }

    public static Command retractIntakeCommand(Arm arm) {
        return arm.setVoltageCommand(() -> Units.Volts.of(8))
                .withTimeout(0.75);
    }

    public static Command deployIntakeCommand(Arm arm) {
        return arm.setVoltageCommand(() -> Units.Volts.of(-2)).withTimeout(0.37);
    }

    public static Command shootAnywhereCommand(Drivetrain drivetrain, Shooter shooter, Pivot pivot) {
        return Commands.parallel(
                drivetrain.controlledRotateCommand(() -> RobotCommands.angleTargetPosition(drivetrain)),
                shooter.spinAtVelocityCommand(
                        () -> Shooter.Constants.DISTANCE_TO_RPS.get(
                                RobotCommands.distanceTargetPosition(drivetrain))),
                pivot.moveToArbitraryPositionCommand(
                        () -> Pivot.Constants.DISTANCE_TO_ANGLE.get(RobotCommands.distanceTargetPosition(drivetrain))));
    }

    public static boolean isInAnyTrench(Pose2d pose) {
        return Constants.RED_RIGHT_TRENCH.isInRect(pose);
    }

    public static Distance distanceTargetPosition(Drivetrain drivetrain) {
        Pose2d robotPosition = drivetrain.drivetrain.getPose();
        Translation2d targetPosition = new Translation2d(
                Constants.FIELD_CONSTANTS.HUB_POSE.getX(),
                Constants.FIELD_CONSTANTS.HUB_POSE.getY());

        double dx = Math.abs(targetPosition.getX() - robotPosition.getX());
        double dy = Math.abs(targetPosition.getY() - robotPosition.getY());

        double deltaD = Math.hypot(dy, dx);
        Distance DistanceTargetPosition = Units.Meters.of(deltaD);

        return DistanceTargetPosition;
    }

    public static Angle angleTargetPosition(Drivetrain drivetrain) {
        Pose2d robotPosition = drivetrain.drivetrain.getPose();
        Pose3d hubPose = RobotCommands.getHubPose();
        Translation2d targetPosition = new Translation2d(hubPose.getX(), hubPose.getY());

        double dx = targetPosition.getX() - robotPosition.getX();
        double dy = targetPosition.getY() - robotPosition.getY();

        double deltaD = Math.atan2(dy, dx) + Math.PI;
        System.out.println(deltaD);

        return Units.Radians.of(deltaD);
    }

    public static Angle alignTrenchAngle(Drivetrain drivetrain) {
        double robotAngle = drivetrain.drivetrain.getRawYaw().in(Units.Degrees);

        double distTo0 = Math.abs(robotAngle - 0.0);
        double distTo180 = Math.abs(robotAngle - 180.0);

        if (distTo0 <= distTo180) {
            return Units.Degrees.of(0.0);
        } else {
            return Units.Degrees.of(180.0);
        }
    }

    public static Distance distanceHub(Drivetrain drivetrain) {
        Pose2d robotPosition = drivetrain.drivetrain.getPose();
        Translation2d hubPosition = new Translation2d(
                Constants.FIELD_CONSTANTS.RED_HUB_POSE.getX(),
                Constants.FIELD_CONSTANTS.RED_HUB_POSE.getY());

        double dx = Math.abs(hubPosition.getX() - robotPosition.getX());
        double dy = Math.abs(hubPosition.getY() - robotPosition.getY());

        double distanceTargetPosition = Math.hypot(dx, dy);

        return Units.Meters.of(distanceTargetPosition);
    }

    public static Pose3d getHubPose() {
        Pose3d hubPose = Utils.shouldFlipValueToRed()
                ? Constants.FIELD_CONSTANTS.RED_HUB_POSE
                : Constants.FIELD_CONSTANTS.BLUE_HUB_POSE;

        return hubPose;
    }

}
