package frc.robot;

import static frc.robot.Constants.BLUE_LEFT;
import static frc.robot.Constants.BLUE_RIGHT;
import static frc.robot.Constants.RED_LEFT;
import static frc.robot.Constants.RED_RIGHT;

import java.util.Set;
import java.util.function.Supplier;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.*;

public class RobotCommands {
        public static Command printShootPosesCommand() {
                return Commands.run(() -> {
                        System.out.println("==== SHOOT POSES ====");

                        System.out.println("RED_RIGHT: " + RED_RIGHT);
                        System.out.println("RED_LEFT: " + RED_LEFT);
                        System.out.println("BLUE_RIGHT: " + BLUE_RIGHT);
                        System.out.println("BLUE_LEFT: " + BLUE_LEFT);

                        System.out.println("=====================");
                });
        }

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
                return drivetrain.controlledRotateCommand(() -> {
                        double rotation = drivetrain.drivetrain.getRotation().getDegrees();
                        double target = (-90.0 < rotation && rotation < 90.0) ? 180.0 : 0.0;

                        System.out.println("Rot: " + rotation + " -> Target: " + target);

                        return Units.Degrees.of(target);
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

                                ).withTimeout(0.35),

                                Commands.parallel(
                                                feeder.setOverridenSpeedCommand(() -> -0.1),
                                                shooter.spinAtVelocityCommand(() -> Shooter.Constants.NORMAL_SPEED)

                                ).withTimeout(0.25),

                                Commands.parallel(
                                                shooter.spinAtVelocityCommand(() -> Shooter.Constants.NORMAL_SPEED),
                                                intake.runRollersCommand(),
                                                feeder.setOverridenSpeedCommand(() -> 0.5),
                                                Commands.sequence(
                                                                hopper.setOverridenSpeedCommand(() -> 0.7)
                                                                                .withTimeout(.75),
                                                                hopper.setOverridenSpeedCommand(() -> 0.0)
                                                                                .withTimeout(0.1))
                                                                .repeatedly(),
                                                Commands.sequence(
                                                                arm.setVoltageCommand(() -> Units.Volts.of(6))
                                                                                .withTimeout(0.35),
                                                                arm.setVoltageCommand(() -> Units.Volts.of(-0.1 * 12))
                                                                                .withTimeout(1))
                                                                .repeatedly())

                );

        }

        // public static Command alignShootCommand(Drivetrain drivetrain) {
        // Pose2d shootPose = findNearestPosition(drivetrain,
        // Constants.SHOOT_POSITION_LEFT.SHOOT_POS,
        // Constants.SHOOT_POSITION_RIGHT.SHOOT_POS);

        // return drivetrain.driveToPoseCommand(() -> shootPose);
        // }

        // public static Command alignShootCommand(Drivetrain drivetrain) {
        // Pose2d shootPose = findNearestPosition(drivetrain,
        // Constants.SHOOT_POSITION_LEFT.SHOOT_POS,
        // Constants.SHOOT_POSITION_RIGHT.SHOOT_POS);

        // return drivetrain.driveToPoseCommand(() -> shootPose);
        // }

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
                if (distToPose1 <= distToPose2) {
                        System.out.println(distToPose1);
                        System.out.println(distToPose2);

                        return pose1;
                } else {
                        return pose2;
                }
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
