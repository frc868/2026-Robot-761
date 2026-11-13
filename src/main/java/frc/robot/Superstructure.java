package frc.robot;

import java.util.Optional;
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
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.subsystems.Arm;
import frc.robot.subsystems.Drivetrain;
import frc.robot.subsystems.Feeder;
import frc.robot.subsystems.Hopper;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.Pivot;
import frc.robot.subsystems.Shooter;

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

        @Log
        public final Trigger isAllianceHubActive;

        @Log
        public final Trigger isAlignedToShoot;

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

                isAlignedToShoot = new Trigger(() -> MathUtil.isNear(drivetrain.drivetrain.getRotation().getDegrees(),
                                getFaceHubAngle().in(Units.Degrees),
                                Constants.MechanismConstants.SHOOT_ALIGN_TOLERANCE_DEG));

                // Lifted directly from 868 which was lifted from wpilib docs
                isAllianceHubActive = new Trigger(() -> { // TODO needs overrides if we want to use it
                        Optional<Alliance> alliance = DriverStation.getAlliance();
                        // If we have no alliance, we cannot be enabled, therefore no hub.
                        if (alliance.isEmpty()) {
                                return false;
                        }
                        // Hub is always enabled in autonomous.
                        if (DriverStation.isAutonomousEnabled()) {
                                return true;
                        }
                        // At this point, if we're not teleop enabled, there is no hub.
                        if (!DriverStation.isTeleopEnabled()) {
                                return false;
                        }

                        // We're teleop enabled, compute.
                        double matchTime = DriverStation.getMatchTime();
                        String gameData = DriverStation.getGameSpecificMessage();
                        // If we have no game data, we cannot compute, assume hub is active, as its
                        // likely early in teleop.
                        if (gameData.isEmpty()) {
                                return true;
                        }
                        boolean redInactiveFirst = false;
                        switch (gameData.charAt(0)) {
                                case 'R' -> redInactiveFirst = true;
                                case 'B' -> redInactiveFirst = false;
                                default -> {
                                        // If we have invalid game data, assume hub is active.
                                        return true;
                                }
                        }

                        // Shift was is active for blue if red won auto, or red if blue won auto.
                        boolean shift1Active = switch (alliance.get()) {
                                case Red -> !redInactiveFirst;
                                case Blue -> redInactiveFirst;
                        };

                        if (matchTime > 130) {
                                // Transition shift, hub is active.
                                return true;
                        } else if (matchTime > 105) {
                                // Shift 1
                                return shift1Active;
                        } else if (matchTime > 80) {
                                // Shift 2
                                return !shift1Active;
                        } else if (matchTime > 55) {
                                // Shift 3
                                return shift1Active;
                        } else if (matchTime > 30) {
                                // Shift 4
                                return !shift1Active;
                        } else {
                                // End game, hub always active.
                                return true;
                        }
                });
        }

        /**
         * Creates a command that gets all subsystems ready to shoot
         * 
         * @return the command
         */
        public Command prepShootCommand() {
                return Commands.parallel(
                                // drivetrain.controlledRotateCommand(() -> getFaceHubAngle()),

                                shooter.spinAtVelocityCommand(
                                                () -> Shooter.Constants.DISTANCE_TO_RPS.get(
                                                                getHubDistance())),
                                pivot.moveToArbitraryPositionCommand(
                                                () -> Pivot.Constants.DISTANCE_TO_ANGLE.get(getHubDistance())),
                                intake.setVoltageCommand(() -> Units.Volts
                                                .of(Constants.MechanismConstants.INTAKE_SHOOTING_VOLTAGE)),
                                feeder.runRollersCommand()).withName("superstructure.prepShootCommand");
        }

        /**
         * Creates a command that gets the robot ready to shoot during auto, only
         * difference is the lack of drivetrain alignment
         * 
         * @return the command
         */
        public Command prepAutoShootCommand() {
                return Commands.parallel(
                                shooter.spinAtVelocityCommand(
                                                () -> Shooter.Constants.DISTANCE_TO_RPS.get(
                                                                getHubDistance())),
                                pivot.moveToArbitraryPositionCommand(
                                                () -> Pivot.Constants.DISTANCE_TO_ANGLE.get(getHubDistance())),
                                intake.setVoltageCommand(() -> Units.Volts
                                                .of(Constants.MechanismConstants.INTAKE_SHOOTING_VOLTAGE)),
                                feeder.runRollersCommand()).withName("superstructure.prepAutoShootCommand");
        }

        /**
         * Command that runs everything to shoot during teleop
         * 
         * @param adjustment stickX adjustment to adjust robot angle manually if the
         *                   shooting is off
         * @return the command
         */
        public Command shootAnywhereCommand(Supplier<Double> adjustment) {
                return Commands.parallel(
                                // make drivetrain wheel lock unless its not within rotation tolerance

                                // Commands.either(
                                // drivetrain.controlledRotateCommand(() -> getFaceHubAngle()).repeatedly(),
                                // drivetrain.wheelLockCommand().repeatedly(),
                                // () -> isAlignedToShoot.getAsBoolean()),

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
                                                () -> Pivot.Constants.DISTANCE_TO_ANGLE.get(getHubDistance())))
                                .withName("superstructure.shootAnywhereCommand");
        }

        /**
         * Creates a command that runs everything to shoot during auto, esentially the
         * same thing as teleop except it runs teleopdrive on its own
         * 
         * @return the commmand
         */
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
                                                () -> Pivot.Constants.DISTANCE_TO_ANGLE.get(getHubDistance())))
                                .withName("superstructure.shootAnywhereAutoCommand");
        }

        /**
         * runs a command to run everything to simply shoot, no spinup, good for
         * shooting at people (with gracious proffesionalism)
         * 
         * @return
         */
        public Command shootSequenceCommand() {
                return Commands.parallel(
                                feeder.runRollersCommand(),
                                shooter.spinAtVelocityCommand(() -> Shooter.Constants.NORMAL_SPEED),
                                intake.runRollersCommand(),
                                hopper.runRollersCommand(),
                                bobIntakeCommand().withTimeout(Constants.MechanismConstants.ARM_BOB_TIME).repeatedly())
                                .withName("superstructure.shootSequenceCommand");

        }

        /**
         * experimental command to bob the intake in a closed loop
         * 
         * @return the command
         */
        public Command bobIntakeCommandClosed() {
                return Commands.sequence(
                                arm.moveToPositionCommand(() -> Arm.Constants.Position.DEPLOY),

                                arm.moveToArbitraryPositionCommand(() -> Units.Degrees.of(80)),

                                Commands.waitSeconds(0.5)).repeatedly()
                                .withName("superstructure.bobIntakeCommandClosed");
        }

        /**
         * primary bobintake commmand which is currently open loop
         * 
         * @return the command
         */
        public Command bobIntakeCommand() {
                return Commands.sequence(
                                arm.setVoltageCommand(() -> Units.Volts.of(12))
                                                .withTimeout(0.25), // old .35

                                arm.setVoltageCommand(() -> Units.Volts.of(-0.15 * 12))
                                                .withTimeout(0.25),
                                Commands.waitSeconds(0.4)
                                                .repeatedly())
                                .withName("superstructure.bobIntakeCommand");

        }

        /**
         * runs a command to reverse everything to "spit" out balls
         * 
         * @return the command
         */
        public Command outTakeCommand() {
                return Commands.parallel(
                                intake.reverseRollersCommand(),
                                feeder.reverseRollersCommand(),
                                hopper.reverseRollersCommand(),
                                shooter.spinAtVelocityCommand(() -> Units.RotationsPerSecond.of(-10)))
                                .withName("superstructure.outTakeCommand");
        }

        /**
         * runs a command to shootwhere which is kinda broken cuz of distance stuff but
         * who cares
         * 
         * @return the command
         */
        public Command shootSomewhereCommand(double speed) {
                return Commands.parallel(
                                feeder.setOverridenSpeedCommand(() -> -0.5),
                                hopper.setOverridenSpeedCommand(() -> 0.5),
                                intake.setVoltageCommand(() -> Units.Volts.of(
                                                Constants.MechanismConstants.INTAKE_SHOOTING_VOLTAGE)),
                                shooter.setOverridenSpeedCommand(() -> 0.6),
                                pivot.moveToArbitraryPositionCommand(() -> Units.Degrees.of(15)))
                                .withName("superstructure.shootSomewhereCommand");
        }

        public Command prepShootSomewhereCommand(double speed) {
                return Commands.parallel(
                                // drivetrain.controlledRotateCommand(() -> getFaceHubAngle()),

                                                               shooter.setOverridenSpeedCommand(() -> 0.6),

                                                                pivot.moveToArbitraryPositionCommand(()->Units.Degrees.of(15))
,
                                intake.setVoltageCommand(() -> Units.Volts
                                                .of(Constants.MechanismConstants.INTAKE_SHOOTING_VOLTAGE)),
                                hopper.setOverridenSpeedCommand(() -> 0.5),

                                feeder.setOverridenSpeedCommand(() -> 0.5)).withName("superstructure.prepShootCommand");
        }

        public Command passingCommand() {
                return feeder.reverseRollersCommand().withTimeout(0.25).andThen(Commands.parallel(
                                drivetrain.controlledRotateCommand(() -> Units.Degrees.of(180)),
                                feeder.setVoltageCommand(() -> Units.Volts.of(12)),
                                hopper.runRollersCommand(),
                                bobIntakeCommand().withTimeout(Constants.MechanismConstants.ARM_BOB_TIME).repeatedly(),
                                intake.setVoltageCommand(() -> Units.Volts
                                                .of(Constants.MechanismConstants.INTAKE_SHOOTING_VOLTAGE)),

                                shooter.setOverridenSpeedCommand(() -> 1.0),
                                pivot.moveToArbitraryPositionCommand(() -> Units.Degrees.of(-25))))

                                .withName("superstructure.passingCommand");
        }

        public Command passingOldCommand() {
                return feeder.reverseRollersCommand().withTimeout(0.25).andThen(Commands.parallel(
                                drivetrain.controlledRotateCommand(() -> Units.Degrees.of(180)),
                                feeder.setVoltageCommand(() -> Units.Volts.of(12)),
                                hopper.runRollersCommand(),
                                bobIntakeCommand().withTimeout(Constants.MechanismConstants.ARM_BOB_TIME).repeatedly(),
                                intake.setVoltageCommand(() -> Units.Volts
                                                .of(Constants.MechanismConstants.INTAKE_SHOOTING_VOLTAGE)),

                                shooter.setOverridenSpeedCommand(() -> 1.0),
                                pivot.moveToArbitraryPositionCommand(() -> Units.Degrees.of(-25))))

                                .withName("superstructure.passingCommand");
        }

        /**
         * 
         * @return a pose for preset shooting positions
         */
        public Pose2d alignStaticShoot() {

                boolean isRed = Utils.isRobotRedAlliance();

                Pose2d pose1 = isRed ? Constants.RED_LEFT : Constants.BLUE_LEFT;
                Pose2d pose2 = isRed ? Constants.RED_RIGHT : Constants.BLUE_RIGHT;
                Pose2d currentPose = drivetrain.drivetrain.getPose();

                double distToPose1 = currentPose.getTranslation().getDistance(pose1.getTranslation());
                double distToPose2 = currentPose.getTranslation().getDistance(pose2.getTranslation());

                Pose2d chosenPose = (distToPose1 <= distToPose2) ? pose1 : pose2;

                return chosenPose;
        }

        /**
         * 
         * @return read the name
         */
        public Pose2d getClosestPointOnShootingArc() {

                Pose2d robotPose = drivetrain.drivetrain.getPose();
                Pose3d hubPose = getHubPose();

                Translation2d hub = new Translation2d(
                                hubPose.getX(),
                                hubPose.getY());

                // Use one of your preset points to define the radius
                Translation2d referencePoint = Utils.isRobotRedAlliance()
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

        /**
         * creates a command that retracts intake with open loop
         * 
         * @return the command
         */
        public Command retractIntakeCommand() {
                return arm.setVoltageCommand(() -> Units.Volts.of(3))
                                .withTimeout(0.7);
        }

        /**
         * creates a command that deploys intake with open loop
         * 
         * @return the command
         */
        public Command deployIntakeCommand() {
                return arm.setVoltageCommand(() -> Units.Volts.of(-5)).withTimeout(0.75);
        }

        /**
         * experimental trigger for detecting if the drivetrain is in the trench to auto
         * align
         * 
         * @return read the dang name
         */
        public boolean isInAnyTrench() {
                Translation2d pose = drivetrain.drivetrain.getPose().getTranslation();

                return Constants.RED_LEFT_TRENCH.intersects(pose)
                                || Constants.RED_RIGHT_TRENCH.intersects(pose)
                                || Constants.BLUE_RIGHT_TRENCH.intersects(pose)
                                || Constants.BLUE_LEFT_TRENCH.intersects(pose);
        }

        // Copy pasted by yours truely, chatgpt
        /**
         * Finds the closest way to align the robot to 0 or 180 degrees to go under the
         * trench or just for basic alignment
         * 
         * @return angle to go to
         */
        public Angle alignTrenchAngle() {
                double robotRadians = drivetrain.drivetrain.getRotation().getRadians();

                double target0 = 0.0;
                double target180 = Math.PI;

                double distTo0 = Math.abs(Math.atan2(
                                Math.sin(robotRadians - target0),
                                Math.cos(robotRadians - target0)));

                double distTo180 = Math.abs(Math.atan2(
                                Math.sin(robotRadians - target180),
                                Math.cos(robotRadians - target180)));
                double chosen;
                if (Utils.isRobotRedAlliance()) {
                        chosen = (distTo0 < distTo180) ? target180 : target0;
                } else {
                        chosen = (distTo0 < distTo180) ? target0 : target180;

                }

                return Units.Radians.of(chosen);
        }

        @Log
        /**
         * 
         * @return take a guess
         */
        public Distance getHubDistance() {
                Pose2d robotPosition = drivetrain.drivetrain.getPose();
                Pose3d hubPose = getHubPose();

                double dx = Math.abs(hubPose.getX() - robotPosition.getX());
                double dy = Math.abs(hubPose.getY() - robotPosition.getY());

                double distanceTargetPosition = Math.hypot(dx, dy);

                return Units.Meters.of(distanceTargetPosition);
        }

        /**
         * 
         * @param adjustment manual adjustment for the angle
         * @return guess
         */
        public Angle getFaceHubAngle(Supplier<Double> adjustment) {
                Pose2d robotPosition = drivetrain.drivetrain.getPose();
                Pose3d hubPose = getHubPose();

                double dx = hubPose.getX() - robotPosition.getX();
                double dy = hubPose.getY() - robotPosition.getY();

                double deadband = MathUtil.applyDeadband(adjustment.get(), 0.05);
                // atan2 x ][\already returns radians
                double radians = Math.atan2(dy, dx);
                double degrees = radians * (180 / Math.PI);
                double degreeAdjustment = deadband * -3;

                degrees = degrees + degreeAdjustment;

                // Flip if needed
                if (Utils.isRobotRedAlliance()) {
                        degrees += 180;
                }

                return Units.Degrees.of(degrees);
        }

        /**
         * 
         * @return i sure wonder what this does
         */
        public Angle getFaceHubAngle() {
                Pose2d robotPosition = drivetrain.drivetrain.getPose();
                Pose3d hubPose = getHubPose();

                double dx = hubPose.getX() - robotPosition.getX();
                double dy = hubPose.getY() - robotPosition.getY();

                // atan2 already returns radians
                double deltaRadians = Math.atan2(dy, dx);

                // Flip if needed
                if (Utils.isRobotRedAlliance()) {
                        deltaRadians += Math.PI;
                }

                return Units.Radians.of(deltaRadians);
        }

        /**
         * 
         * @return this shouldnt need a javadoc
         */
        public Pose3d getHubPose() {
                return Utils.isRobotRedAlliance()
                                ? Constants.FIELD_CONSTANTS.RED_HUB_POSE
                                : Constants.FIELD_CONSTANTS.BLUE_HUB_POSE;
        }

}
