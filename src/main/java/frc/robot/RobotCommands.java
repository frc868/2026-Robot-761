package frc.robot;


import java.util.function.Supplier;

import com.techhounds.houndutil.houndlib.Utils;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.units.Units;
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
                                                Commands.sequence(
                                                                arm.setVoltageCommand(() -> Units.Volts.of(6))
                                                                                .withTimeout(0.35),
                                                                arm.setVoltageCommand(() -> Units.Volts.of(-0.1 * 12))
                                                                                .withTimeout(1))
                                                                .repeatedly())

                );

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

        public static Pose2d alignStaticShoot(Drivetrain drivetrain) {
                boolean isRed = Utils.shouldFlipValueToRed();

                Pose2d pose1;
                Pose2d pose2;

                if (isRed) {
                        pose1 = Constants.RED_RIGHT;
                        pose2 = Constants.RED_LEFT;
                } else {
                        pose1 = Constants.BLUE_RIGHT;
                        pose2 = Constants.BLUE_LEFT;
                }

                Pose2d currentPose = drivetrain.drivetrain.getPose();

                double distToPose1 = currentPose.getTranslation().getDistance(pose1.getTranslation());
                double distToPose2 = currentPose.getTranslation().getDistance(pose2.getTranslation());

                Pose2d chosenPose = (distToPose1 <= distToPose2) ? pose1 : pose2;

                return chosenPose;
        }
}
