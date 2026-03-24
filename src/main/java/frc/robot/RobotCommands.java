package frc.robot;

import java.util.function.Supplier;

import com.techhounds.houndutil.houndlib.Rectangle2d;
import com.techhounds.houndutil.houndlib.Utils;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.*;

public class RobotCommands {
        public static Command alignTrenchCommand(Drivetrain drivetrain) {
                return drivetrain.controlledRotateCommand(() -> {
                        // double rotation = drivetrain.drivetrain.getRotation().getDegrees();
                        double rotation = drivetrain.drivetrain.getRawYaw().in(Units.Degrees);

                        double target = (-90.0 < rotation && rotation < 90.0) ? 180.0 : 0.0;

                        // System.out.println("Rot: " + rotation + " -> Target: " + target);

                        return Units.Degrees.of(target);
                });
        }

        public static Command shootSequenceCommand(Shooter shooter, Feeder feeder, Hopper hopper, Intake intake,
                        Arm arm) {
                return Commands.sequence(
                                Commands.parallel(
                                                shooter.spinAtVelocityCommand(() -> Shooter.Constants.NORMAL_SPEED),
                                                intake.runRollersCommand()).withTimeout(0.35),

                                Commands.parallel(
                                                feeder.setOverridenSpeedCommand(() -> -0.1),
                                                shooter.spinAtVelocityCommand(() -> Shooter.Constants.NORMAL_SPEED))
                                                .withTimeout(0.25),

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
                                                RobotCommands.bobIntake(arm).withTimeout(1.25).repeatedly()));

        }

        public static Command bobIntake(Arm arm) {
                return Commands.sequence(
                                arm.setVoltageCommand(() -> Units.Volts.of(4))
                                                .withTimeout(0.45), // old .35

                                arm.setVoltageCommand(() -> Units.Volts.of(-0.1 * 12))
                                                .withTimeout(0.7),

                                arm.setVoltageCommand(() -> Units.Volts.of(0))
                                                .withTimeout(0.3)
                                                .repeatedly());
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

        public static Command deployIntakeCommand(Arm arm) {
                return arm.setVoltageCommand(() -> Units.Volts.of(2))
                                .withTimeout(0.6);
        }

        public static Command retractIntakeCommand(Arm arm) {
                return arm.setVoltageCommand(() -> Units.Volts.of(-2)).withTimeout(0.37);
        }

        public static Angle autoAlignTrench(Drivetrain drivetrain) {
                Pose2d robotPosition = drivetrain.drivetrain.getPose();
                Angle targetAngle = null;

                if (isInAnyTrench(robotPosition)) {
                        targetAngle = RobotCommands.alignTrenchAngle(drivetrain);
                }

                return targetAngle;

        }

        public static boolean isInAnyTrench(Pose2d pose) {
                return Constants.TRENCH_1.isInRect(pose)
                                || Constants.TRENCH_2.isInRect(pose)
                                || Constants.TRENCH_3.isInRect(pose)
                                || Constants.TRENCH_4.isInRect(pose);
        }

        public static Angle alignTrenchAngle(Drivetrain drivetrain) {
                double robotAngle = drivetrain.drivetrain.getRawYaw().in(Units.Degrees);

                double distTo0 = Math.abs(robotAngle - 0.0);
                double distTo180 = Math.abs(robotAngle - 180.0);

                System.out.println(distTo0);
                System.out.println(distTo180);

                if (distTo0 <= distTo180) {
                        return Units.Degrees.of(0.0);
                } else {
                        return Units.Degrees.of(180.0);
                }
        }

}
