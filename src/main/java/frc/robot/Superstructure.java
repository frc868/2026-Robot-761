package frc.robot;

import java.util.function.Supplier;

import com.techhounds.houndutil.houndlib.Utils;
import com.techhounds.houndutil.houndlog.annotations.Log;
import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.subsystems.*;

@LoggedObject
public class Superstructure {
        private final Drivetrain drivetrain;
        private final Shooter shooter;
        private final Arm arm;
        private final Pivot pivot;
        private final Intake intake;
        private final Hopper hopper;
        private final Feeder feeder;

        @Log
        public final Trigger isReadyToShoot;

        @Log
        public final Trigger isInTrench;

        @Log
        public final Trigger shooterInitialized;

        Superstructure(Drivetrain drivetrain, Shooter shooter, Arm arm, Pivot pivot, Intake intake, Hopper hopper,
                        Feeder feeder) {

                this.drivetrain = drivetrain;
                this.shooter = shooter;
                this.arm = arm;
                this.pivot = pivot;
                this.intake = intake;
                this.hopper = hopper;
                this.feeder = feeder;

                isReadyToShoot = drivetrain.isAtGoal;

                isInTrench = new Trigger(() -> isInAnyTrench());

                shooterInitialized = new Trigger(() -> pivot.getInitialized());

        }

        public Command prepShootCommand() {
                return Commands.parallel(
                                drivetrain.controlledRotateCommand(() -> getFaceHubAngle()),

                                shooter.spinAtVelocityCommand(
                                                () -> Shooter.Constants.DISTANCE_TO_RPS.get(
                                                                getHubDistance())),
                                pivot.moveToArbitraryPositionCommand(
                                                () -> Pivot.Constants.DISTANCE_TO_ANGLE.get(getHubDistance())),
                                intake.setVoltageCommand(() -> Units.Volts
                                                .of(Constants.MechanismConstants.INTAKE_SHOOTING_VOLTAGE)),
                                feeder.reverseRollersCommand());
        }

        public Command prepAutoShootCommand() {
                return Commands.parallel(
                                shooter.spinAtVelocityCommand(
                                                () -> Shooter.Constants.DISTANCE_TO_RPS.get(
                                                                getHubDistance())),
                                pivot.moveToArbitraryPositionCommand(
                                                () -> Pivot.Constants.DISTANCE_TO_ANGLE.get(getHubDistance())),
                                intake.setVoltageCommand(() -> Units.Volts
                                                .of(Constants.MechanismConstants.INTAKE_SHOOTING_VOLTAGE)),
                                feeder.reverseRollersCommand());
        }

        public Command shootAnywhereCommand(Supplier<Double> adjustment) {
                return Commands.parallel(
                                drivetrain.controlledRotateCommand(() -> getFaceHubAngle(adjustment)).repeatedly(),

                                feeder.runRollersCommand(),
                                hopper.runRollersCommand(),
                                bobIntakeCommand().withTimeout(Constants.MechanismConstants.ARM_BOB_TIME).repeatedly(),
                                intake.setVoltageCommand(() -> Units.Volts
                                                .of(Constants.MechanismConstants.INTAKE_SHOOTING_VOLTAGE)),

                                shooter.spinAtVelocityCommand(
                                                () -> Shooter.Constants.DISTANCE_TO_RPS.get(
                                                                getHubDistance())),
                                pivot.moveToArbitraryPositionCommand(
                                                () -> Pivot.Constants.DISTANCE_TO_ANGLE.get(getHubDistance())));
        }

        public Command shootAnywhereAutoCommand() {
                return Commands.parallel(
                                drivetrain.controlledRotateCommand(() -> getFaceHubAngle()),
                                drivetrain.teleopDriveCommand(() -> 0, () -> 0, () -> 0),
                                feeder.runRollersCommand(),
                                hopper.runRollersCommand(),
                                bobIntakeCommand().withTimeout(Constants.MechanismConstants.ARM_BOB_TIME).repeatedly(),
                                intake.setVoltageCommand(() -> Units.Volts
                                                .of(Constants.MechanismConstants.INTAKE_SHOOTING_VOLTAGE)),

                                shooter.spinAtVelocityCommand(
                                                () -> Shooter.Constants.DISTANCE_TO_RPS.get(
                                                                getHubDistance())),
                                pivot.moveToArbitraryPositionCommand(
                                                () -> Pivot.Constants.DISTANCE_TO_ANGLE.get(getHubDistance())));
        }

        public Command shootSequenceCommand() {
                return Commands.parallel(
                                // Commands.waitUntil(isReadyToShoot),
                                feeder.runRollersCommand(),
                                shooter.spinAtVelocityCommand(() -> Shooter.Constants.NORMAL_SPEED),
                                intake.runRollersCommand(),
                                hopper.runRollersCommand(),
                                bobIntakeCommand().withTimeout(Constants.MechanismConstants.ARM_BOB_TIME).repeatedly());

        }

        public Command bobIntakeCommandClosed() {
                return Commands.sequence(
                                arm.moveToPositionCommand(() -> Arm.Constants.Position.STOW)
                                                .withTimeout(1),

                                arm.moveToArbitraryPositionCommand(() -> Units.Degrees.of(50))
                                                .withTimeout(1),

                                Commands.waitSeconds(0.5)).repeatedly();
        }

        public Command bobIntakeCommand() {
                return Commands.sequence(
                                arm.setVoltageCommand(() -> Units.Volts.of(12))
                                                .withTimeout(0.25), // old .35

                                arm.setVoltageCommand(() -> Units.Volts.of(-0.15 * 12))
                                                .withTimeout(0.25),
                                Commands.waitSeconds(0.5)
                                                .repeatedly());

        }

        public Command outTakeCommand() {
                return Commands.parallel(
                                intake.reverseRollersCommand(),
                                feeder.reverseRollersCommand(),
                                hopper.reverseRollersCommand(),
                                shooter.spinAtVelocityCommand(() -> Units.RotationsPerSecond.of(-10)));
        }

        public Command shootSomewhereCommand() {
                return Commands.parallel(
                                feeder.runRollersCommand(),
                                hopper.runRollersCommand(),
                                bobIntakeCommand().withTimeout(Constants.MechanismConstants.ARM_BOB_TIME).repeatedly(),
                                intake.setVoltageCommand(() -> Units.Volts
                                                .of(Constants.MechanismConstants.INTAKE_SHOOTING_VOLTAGE)),

                                shooter.spinAtVelocityCommand(
                                                () -> Shooter.Constants.DISTANCE_TO_RPS.get(
                                                                getHubDistance())),
                                pivot.moveToArbitraryPositionCommand(
                                                () -> Pivot.Constants.DISTANCE_TO_ANGLE.get(getHubDistance())));
        }

        public Pose2d alignStaticShoot() {

                boolean isRed = Utils.shouldFlipValueToRed();

                Pose2d pose1 = isRed ? Constants.RED_LEFT : Constants.BLUE_LEFT;
                Pose2d pose2 = isRed ? Constants.RED_RIGHT : Constants.BLUE_RIGHT;
                Pose2d currentPose = drivetrain.drivetrain.getPose();

                double distToPose1 = currentPose.getTranslation().getDistance(pose1.getTranslation());
                double distToPose2 = currentPose.getTranslation().getDistance(pose2.getTranslation());

                Pose2d chosenPose = (distToPose1 <= distToPose2) ? pose1 : pose2;

                return chosenPose;
        }

        public Pose2d getClosestPointOnShootingArc() {

                Pose2d robotPose = drivetrain.drivetrain.getPose();
                Pose3d hubPose = getHubPose();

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

        public Command retractIntakeCommand() {
                return arm.setVoltageCommand(() -> Units.Volts.of(3))
                                .withTimeout(0.7);
        }

        public Command deployIntakeCommand() {
                return arm.setVoltageCommand(() -> Units.Volts.of(-5)).withTimeout(0.3);
        }

        public boolean isInAnyTrench() {
                Pose2d pose = drivetrain.drivetrain.getPose();

                return Constants.RED_LEFT_TRENCH.isInRect(pose)
                                || Constants.RED_RIGHT_TRENCH.isInRect(pose)
                                || Constants.BLUE_RIGHT_TRENCH.isInRect(pose)
                                || Constants.BLUE_LEFT_TRENCH.isInRect(pose);
        }

        // Copy pasted by yours truely, chatgpt
        public Angle alignTrenchAngle() {
                double robotRadians = Math.atan2(
                                Math.sin(drivetrain.drivetrain.getRawYaw().in(Units.Radians)),
                                Math.cos(drivetrain.drivetrain.getRawYaw().in(Units.Radians)));

                double[] targets = Utils.shouldFlipValueToRed()
                                ? new double[] { 0.0, Math.PI } // flipped: 0→π, π→0
                                : new double[] { Math.PI, 0.0 };

                double chosen = targets[0];
                double minDist = Double.MAX_VALUE;

                for (double target : targets) {
                        double dist = Math.abs(Math.atan2(
                                        Math.sin(robotRadians - target),
                                        Math.cos(robotRadians - target)));
                        if (dist < minDist) {
                                minDist = dist;
                                chosen = target;
                        }
                }

                return Units.Radians.of(chosen);
        }

        @Log
        public Distance getHubDistance() {
                Pose2d robotPosition = drivetrain.drivetrain.getPose();
                Pose3d hubPose = getHubPose();

                double dx = Math.abs(hubPose.getX() - robotPosition.getX());
                double dy = Math.abs(hubPose.getY() - robotPosition.getY());

                double distanceTargetPosition = Math.hypot(dx, dy);

                return Units.Meters.of(distanceTargetPosition);
        }

        public Angle getFaceHubAngle(Supplier<Double> adjustment) {
                Pose2d robotPosition = drivetrain.drivetrain.getPose();
                Pose3d hubPose = getHubPose();

                double dx = hubPose.getX() - robotPosition.getX();
                double dy = hubPose.getY() - robotPosition.getY();
                
                        double deadband = MathUtil.applyDeadband(adjustment.get(), 0.1);
                // atan2 x      ][\already returns radians
                double radians = Math.atan2(dy, dx);
                double degrees = radians * (180 / Math.PI);
                double degreeAdjustment = deadband * -10;

                degrees = degrees + degreeAdjustment;

                // Flip if needed
                if (Utils.shouldFlipValueToRed()) {
                        degrees += 180;
                }

                return Units.Degrees.of(degrees);
        }

        public Angle getFaceHubAngle() {
                Pose2d robotPosition = drivetrain.drivetrain.getPose();
                Pose3d hubPose = getHubPose();

                double dx = hubPose.getX() - robotPosition.getX();
                double dy = hubPose.getY() - robotPosition.getY();

                // atan2 already returns radians
                double deltaRadians = Math.atan2(dy, dx);

                // Flip if needed
                if (Utils.shouldFlipValueToRed()) {
                        deltaRadians += Math.PI;
                }

                return Units.Radians.of(deltaRadians);
        }

        public Pose3d getHubPose() {
                Pose3d hubPose = Utils.shouldFlipValueToRed()
                                ? Constants.FIELD_CONSTANTS.RED_HUB_POSE
                                : Constants.FIELD_CONSTANTS.BLUE_HUB_POSE;

                return hubPose;
        }

}
