package frc.robot;

import java.util.function.Supplier;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.*;

public class RobotCommands {

    /**
     * Runs everything needed except feeder for shooting using shot calculated
     * values
     */
    public static Command prepSotmCommand(Drivetrain drivetrain, Shooter shooter, Pivot pivot, Intake intake,
            Hopper hopper,
            ShotCalculator shotCalculator) {
        Supplier<ShotCalculator.ShotData> shotSupplier = () -> shotCalculator.getLatestShotData();

        return Commands.parallel(
                drivetrain.controlledRotateCommand(() -> shotSupplier.get().getTheta()),
                shooter.spinAtVelocityCommand(() -> shotSupplier.get().getVelocity()),
                pivot.moveToArbitraryPositionCommand(() -> shotSupplier.get().getAngle()),
                intake.runRollersCommand(),
                Commands.sequence(
                        hopper.setOverridenSpeedCommand(() -> 0.8).withTimeout(1),
                        hopper.setOverridenSpeedCommand(() -> 0.6).withTimeout(1))
                        .repeatedly());

    }

    /** Runs shooter, intake, and hopper mostly used for testing purposes */
    public static Command prepShootBasicCommand(Shooter shooter, Hopper hopper, Intake intake) {
        return Commands.parallel(
                shooter.spinAtVelocityCommand(() -> Shooter.Constants.NORMAL_SPEED),
                Commands.sequence(
                        hopper.setOverridenSpeedCommand(() -> 0.8).withTimeout(1),
                        hopper.setOverridenSpeedCommand(() -> 0.6).withTimeout(1))
                        .repeatedly());
    }

    public static Command resetAllSubsystemsCommand(Climber climber, AutoClimber autoClimber, Arm arm,
            Pivot pivot) {
        return Commands.sequence(
                autoClimber.resetPositionCommand(),
                arm.resetPositionCommand(),
                pivot.resetPositionCommand());
    }

    public static Command alignTrenchCommand(Drivetrain drivetrain) {
        return Commands.runOnce(() -> {
            double rotation = drivetrain.drivetrain.getRotation().getDegrees();

            rotation = drivetrain.drivetrain.getRotation().getDegrees();

            double distTo0 = Math.abs(rotation);
            double distTo180 = Math.abs(Math.abs(rotation) - 180);

            double target = (distTo0 <= distTo180) ? 0.0 : 180.0;
            drivetrain.controlledRotateCommand(() -> Units.Degrees.of(target)).schedule();
        });
    }

    public static Command shootSequenceCommand(Shooter shooter, Feeder feeder, Hopper hopper, Intake intake,
            Arm arm) {
        return Commands.sequence(
                Commands.parallel(
                        shooter.spinAtVelocityCommand(() -> Shooter.Constants.NORMAL_SPEED),
                        intake.runRollersCommand(),
                        Commands.sequence(
                                hopper.setOverridenSpeedCommand(() -> 0.5)
                                        .withTimeout(1),
                                hopper.setOverridenSpeedCommand(() -> 0.5)
                                        .withTimeout(1))
                                .repeatedly()

                ).withTimeout(1),

                feeder.setOverridenSpeedCommand(() -> -0.1).withTimeout(0.25),

                Commands.parallel(
                        shooter.spinAtVelocityCommand(() -> Shooter.Constants.NORMAL_SPEED),
                        intake.runRollersCommand(),
                        feeder.setOverridenSpeedCommand(() -> 0.5),
                        Commands.sequence(
                                hopper.setOverridenSpeedCommand(() -> 0.5)
                                        .withTimeout(1),
                                hopper.setOverridenSpeedCommand(() -> 0.5)
                                        .withTimeout(1))
                                .repeatedly(),
                        Commands.sequence(
                                arm.setOverridenSpeedCommand(() -> 0.3)
                                        .withTimeout(0.5),
                                arm.setOverridenSpeedCommand(() -> 0.01)
                                        .withTimeout(1))
                                .repeatedly())

        );

    }

    public static Command alignShootCommand(Drivetrain drivetrain) {
        Pose2d shootPose = findNearestPosition(drivetrain, Constants.SHOOT_POSITION_LEFT,
                Constants.SHOOT_POSITION_RIGHT);

        return drivetrain.driveToPoseCommand(() -> shootPose);
    }

    public static Command runHopperCommand(Hopper hopper) {
        return Commands.sequence(
                hopper.setOverridenSpeedCommand(() -> 0.5)
                        .withTimeout(1),
                hopper.setOverridenSpeedCommand(() -> 0.5)
                        .withTimeout(1))
                .repeatedly();

    }

    public static Pose2d findNearestPosition(Drivetrain drivetrain, Pose2d pose1, Pose2d pose2) {
        Pose2d currentPose = drivetrain.drivetrain.getPose();

        double distToPose1 = currentPose.getTranslation().getDistance(pose1.getTranslation());
        double distToPose2 = currentPose.getTranslation().getDistance(pose2.getTranslation());

        return distToPose1 < distToPose2 ? pose1 : pose2;
    }

    public static Pose2d reflectPose2dWidth(Pose2d pose, double fieldWidth) {
        Translation2d transformedTranslation = new Translation2d(
                pose.getTranslation().getX(),
                fieldWidth - pose.getTranslation().getY());

        Rotation2d transformedHeading = new Rotation2d(
                -pose.getRotation().getRadians());

        return new Pose2d(transformedTranslation, transformedHeading);
    }
}

