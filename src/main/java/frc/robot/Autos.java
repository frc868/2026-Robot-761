package frc.robot;

import java.io.IOException;
import java.util.List;
import java.util.function.Supplier;

import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.util.GeometryUtil;
import com.techhounds.houndutil.houndauto.AutoRoutine;
import com.techhounds.houndutil.houndauto.Reflector;
import com.techhounds.houndutil.houndlib.DoubleContainer;
import com.techhounds.houndutil.houndlib.Utils;

import org.json.simple.parser.ParseException;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants.*;
import frc.robot.subsystems.*;

import frc.robot.subsystems.Arm.Constants.Position;

import frc.robot.subsystems.AutoClimber.Constants.*;

import static frc.robot.subsystems.AutoClimber.Constants.*;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.Rotations;
import static frc.robot.subsystems.Arm.Constants.*;

public class Autos {

        // H = Human
        // D = Depot
        // C = Climb
        // S = Shoot

        // ST = Start
        // SS = StartShoot
        // ES = EndShoot
        // H = HumanPlayer
        // D = Depot
        public static AutoRoutine RIGHTADVANCED(Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm,
                        Climber climber,
                        AutoClimber autoClimber, Intake intake, Hopper hopper, Feeder feeder,
                        ShotCalculator shotCalculator)
                        throws IOException, ParseException {
                PathPlannerPath one = PathPlannerPath.fromChoreoTrajectory("RIGHTADVANCED", 0);
                PathPlannerPath two = PathPlannerPath.fromChoreoTrajectory("RIGHTADVANCED", 1);
                PathPlannerPath three = PathPlannerPath.fromChoreoTrajectory("RIGHTADVANCED", 2);
                PathPlannerPath four = PathPlannerPath.fromChoreoTrajectory("RIGHTADVANCED", 3);

                Pose2d STPose = one.getStartingHolonomicPose().get();

                Command command = Commands.sequence(
                                arm.setVoltageCommand(() -> Units.Volts.of(-6)).withTimeout(0.5), // intake out
                                RobotCommands.shootSequenceCommand(shooter, feeder, hopper, intake, arm)
                                                .withTimeout(5),
                                arm.setVoltageCommand(() -> Units.Volts.of(4)).withTimeout(0.6), // intake in
                                drivetrain.followPathCommand(one),
                                Commands.parallel(
                                                drivetrain.followPathCommand(two),
                                                arm.setVoltageCommand(() -> Units.Volts.of(-6)).withTimeout(0.5)), // intake
                                                                                                                   // out
                                Commands.deadline(
                                                drivetrain.followPathCommand(three),
                                                intake.setOverridenSpeedCommand(() -> 1.0)),
                                Commands.deadline(
                                                drivetrain.followPathCommand(four),
                                                intake.setOverridenSpeedCommand(() -> 1.0)));

                return new AutoRoutine("RIGHTADVANCED", command,
                                List.of(one, two, three, four),
                                STPose);
        }

    public static AutoRoutine LEFTADVANCED(Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm,
            Climber climber,
            AutoClimber autoClimber, Intake intake, Hopper hopper, Feeder feeder,
            ShotCalculator shotCalculator)
            throws IOException, ParseException {
        PathPlannerPath one = PathPlannerPath.fromChoreoTrajectory("LEFTADVANCED", 0);
        PathPlannerPath two = PathPlannerPath.fromChoreoTrajectory("LEFTADVANCED", 1);
        PathPlannerPath three = PathPlannerPath.fromChoreoTrajectory("LEFTADVANCED", 2);
        PathPlannerPath four = PathPlannerPath.fromChoreoTrajectory("LEFTADVANCED", 3);

                //dont shoot preload
                //add lockwheelcommand
        Pose2d STPose = one.getStartingHolonomicPose().get();

        Command command = Commands.sequence(
                arm.setVoltageCommand(() -> Units.Volts.of(-6)).withTimeout(0.5), // intake out
                RobotCommands.shootSequenceCommand(shooter, feeder, hopper, intake, arm)
                        .withTimeout(5),
                arm.setVoltageCommand(() -> Units.Volts.of(4)).withTimeout(0.6), // intake in
                drivetrain.followPathCommand(one),
                Commands.parallel(
                        drivetrain.followPathCommand(two),
                        arm.setVoltageCommand(() -> Units.Volts.of(-6)).withTimeout(0.5)), // intake out
                Commands.deadline(
                        drivetrain.followPathCommand(three),
                        intake.setOverridenSpeedCommand(() -> 1.0)),
                Commands.deadline(
                        drivetrain.followPathCommand(four),
                        intake.setOverridenSpeedCommand(() -> 1.0))
                        );   

        return new AutoRoutine("LEFTADVANCED", command,
                List.of(one, two, three, four),
                STPose);
    }

        public static AutoRoutine LEFT(Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm, Climber climber,
                        AutoClimber autoClimber, Intake intake, Hopper hopper, Feeder feeder,
                        ShotCalculator shotCalculator)
                        throws IOException, ParseException {
                PathPlannerPath ST_SS = PathPlannerPath.fromChoreoTrajectory("LEFT", 0);

                Pose2d STPose = ST_SS.getStartingHolonomicPose().get();

                Supplier<ShotCalculator.ShotData> shotSupplier = () -> shotCalculator.getLatestShotData();

                // Gets end pose of path
                // Pose2d SS_ES_ENDPOSE = SS_ES.getPathPoses().get(SS_ES.getPathPoses().size() -
                // 1);

                Command command = Commands.sequence(
                                arm.setVoltageCommand(() -> Units.Volts.of(-6)).withTimeout(0.5),
                                RobotCommands.shootSequenceCommand(shooter, feeder, hopper, intake, arm).withTimeout(5)

                );
                return new AutoRoutine("LEFT", command,
                                List.of(ST_SS),
                                STPose);
        }

        public static AutoRoutine RIGHT(Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm, Climber climber,
                        AutoClimber autoClimber, Intake intake, Hopper hopper, Feeder feeder,
                        ShotCalculator shotCalculator)
                        throws IOException, ParseException {
                PathPlannerPath ST_SS = PathPlannerPath.fromChoreoTrajectory("RIGHT", 0);

                Pose2d STPose = ST_SS.getStartingHolonomicPose().get();

                Supplier<ShotCalculator.ShotData> shotSupplier = () -> shotCalculator.getLatestShotData();

                // Gets end pose of path
                // Pose2d SS_ES_ENDPOSE = SS_ES.getPathPoses().get(SS_ES.getPathPoses().size() -
                // 1);

                Command command = Commands.sequence(
                                arm.setVoltageCommand(() -> Units.Volts.of(-6)).withTimeout(0.5),
                                RobotCommands.shootSequenceCommand(shooter, feeder, hopper, intake, arm).withTimeout(5)

                );
                return new AutoRoutine("RIGHT", command,
                                List.of(ST_SS),
                                STPose);
        }

        // public static AutoRoutine BUMP(Drivetrain drivetrain, Shooter shooter,
        // Pivot pivot, Arm arm, Climber climber,
        // AutoClimber autoClimber, Intake intake, Hopper hopper, Feeder feeder,
        // ShotCalculator shotCalculator)
        // throws IOException, ParseException {
        // PathPlannerPath ST_SS = PathPlannerPath.fromChoreoTrajectory("BUMP", 0);
        // PathPlannerPath SS_ES = PathPlannerPath.fromChoreoTrajectory("BUMP", 1);
        // PathPlannerPath three = PathPlannerPath.fromChoreoTrajectory("BUMP", 2);

        // Pose2d STPose = ST_SS.getStartingHolonomicPose().get();

        // Supplier<ShotCalculator.ShotData> shotSupplier = () ->
        // shotCalculator.getLatestShotData();

        // Gets end pose of path
        // Pose2d SS_ES_ENDPOSE = SS_ES.getPathPoses().get(SS_ES.getPathPoses().size() -
        // 1);

        // Command command = Commands.sequence(
        // arm.setVoltageCommand(() -> Units.Volts.of(-5)).withTimeout(0.5),
        // Commands.parallel(

        // drivetrain.followPathCommand(ST_SS),
        // intake.runRollersCommand()).withTimeout(2.5),
        // drivetrain.followPathCommand(SS_ES),

        // drivetrain.driveToPoseCommand(() -> Constants.SHOOT_RIGHT),
        // RobotCommands.shootSequenceCommand(shooter, feeder, hopper, intake,
        // arm).withTimeout(5),
        // drivetrain.followPathCommand(three)

        // );
        // return new AutoRoutine("BUMP", command,
        // List.of(ST_SS, SS_ES, three),
        // STPose);
        // }

        // public static AutoRoutine Test(Drivetrain drivetrain, Shooter shooter, Pivot
        // pivot, Arm arm, Climber climber,
        // AutoClimber autoClimber, Intake intake, Hopper hopper, Feeder feeder,
        // ShotCalculator shotCalculator)
        // throws IOException, ParseException {
        // PathPlannerPath ST_SS = PathPlannerPath.fromChoreoTrajectory("Test", 0);
        // PathPlannerPath SS_ES = PathPlannerPath.fromChoreoTrajectory("Test", 1);

        // Pose2d STPose = ST_SS.getStartingHolonomicPose().get();

        // Supplier<ShotCalculator.ShotData> shotSupplier = () ->
        // shotCalculator.getLatestShotData();

        // // Gets end pose of path
        // // Pose2d SS_ES_ENDPOSE =
        // SS_ES.getPathPoses().get(SS_ES.getPathPoses().size() -
        // // 1);

        // Command command = Commands.sequence(
        // drivetrain.followPathCommand(ST_SS),

        // Commands.parallel(
        // Commands.deadline(
        // // drivetrain.driveToPoseCommand(()-> SS_ES_ENDPOSE),
        // // drivetrain.followPathCommand(SS_ES),
        // Commands.sequence(
        // hopper.setOverridenSpeedCommand(
        // () -> 0.8)
        // .withTimeout(1),
        // hopper.setOverridenSpeedCommand(
        // () -> 0.6)
        // .withTimeout(1))
        // .repeatedly(),
        // feeder.setOverridenSpeedCommand(() -> 0.5),
        // shooter.spinAtVelocityCommand(() -> shotSupplier.get()
        // .getVelocity()))));
        // return new AutoRoutine("Test", command,
        // List.of(ST_SS, SS_ES),
        // STPose);
        // }

        // public static AutoRoutine wheelRadiusCharacterization(Drivetrain drivetrain)
        // {
        // // wheel radius (meters) = gyro delta (radians) * drive base radius (meters)
        // /
        // // wheel position delta (radians)

        // DoubleContainer initialGyroRotation = new DoubleContainer(0);
        // DoubleContainer initialWheelPosition = new DoubleContainer(0);
        // Command command = Commands.sequence(
        // drivetrain.teleopDriveCommand(() -> 0, () -> 0, () -> 0.5).alongWith(
        // Commands.waitSeconds(1).andThen(
        // Commands.runOnce(() -> {
        // initialGyroRotation.value = drivetrain.drivetrain
        // .getRawYaw().in(Radians);
        // initialWheelPosition.value = Rotations
        // .of(drivetrain.drivetrain
        // .getModulePositions()[0].distanceMeters
        // / Drivetrain.Constants.SWERVE_CONSTANTS.WHEEL_CIRCUMFERENCE
        // .in(Meters))
        // .in(Radians);
        // })))
        // .withTimeout(10),

        // Commands.waitSeconds(0.5),
        // Commands.runOnce(() -> {
        // System.out.println("################################################");
        // System.out.println("######## Wheel Characterization Results ########");
        // System.out.println("################################################");

        // double gyroDelta = drivetrain.drivetrain.getRawYaw().in(Radians)
        // - initialGyroRotation.value;
        // double wheelPositionDelta = Math.abs(Rotations.of(drivetrain.drivetrain
        // .getModulePositions()[0].distanceMeters
        // / Drivetrain.Constants.SWERVE_CONSTANTS.WHEEL_CIRCUMFERENCE
        // .in(Meters))
        // .in(Radians)
        // - initialWheelPosition.value);

        // double wheelRadius = (gyroDelta
        // * Drivetrain.Constants.DRIVETRAIN_RADIUS.in(Meters))
        // / wheelPositionDelta;

        // System.out.println("Gyro Delta (rad): " + gyroDelta);
        // System.out.println("Wheel Position Delta (rad): " + wheelPositionDelta);
        // System.out.println("Wheel Radius (m): " + wheelRadius);
        // }));

        // return new AutoRoutine("WheelRadius", command, List.of(), Pose2d.kZero);
        // }
}
// public static AutoRoutine HSCl(Drivetrain drivetrain, Shooter shooter, Pivot
// pivot, Arm arm, Climber climber,
// AutoClimber autoClimber, Intake intake, Hopper hopper, Feeder feeder,
// ShotCalculator shotCalculator)
// throws IOException, ParseException {
// PathPlannerPath pathStartToHuman =
// PathPlannerPath.fromChoreoTrajectory("HSC", 0);
// PathPlannerPath pathHumanToAlignShoot =
// PathPlannerPath.fromChoreoTrajectory("HSC", 1);
// PathPlannerPath pathAlignShootToEndShoot =
// PathPlannerPath.fromChoreoTrajectory("HSC", 2);
// PathPlannerPath pathEndShootToClimb =
// PathPlannerPath.fromChoreoTrajectory("HSC", 3);

// Pose2d startingPose = pathStartToHuman.getStartingHolonomicPose().get();

// Supplier<ShotCalculator.ShotData> shotSupplier = () ->
// shotCalculator.getLatestShotData();

// Command command = Commands.sequence(

// );

// return new AutoRoutine("HSC", command,
// List.of(pathStartToHuman, pathHumanToAlignShoot, pathAlignShootToEndShoot,
// pathEndShootToClimb),
// startingPose);
// }

// public static AutoRoutine DSCr(Drivetrain drivetrain, Shooter shooter, Pivot
// pivot, Arm arm, Climber climber,
// AutoClimber autoClimber, Intake intake, Hopper hopper, Feeder feeder,
// ShotCalculator shotCalculator)
// throws IOException, ParseException {
// PathPlannerPath pathStartToDepot =
// PathPlannerPath.fromChoreoTrajectory("DSC", 0);
// PathPlannerPath pathDepotToAlignShoot =
// PathPlannerPath.fromChoreoTrajectory("DSC", 1);
// PathPlannerPath pathAlignShootToEndShoot =
// PathPlannerPath.fromChoreoTrajectory("DSC", 2);
// PathPlannerPath pathEndShootToClimb =
// PathPlannerPath.fromChoreoTrajectory("DSC", 3);

// Pose2d startingPose = pathStartToDepot.getStartingHolonomicPose().get();

// Supplier<ShotCalculator.ShotData> shotSupplier = () ->
// shotCalculator.getLatestShotData();

// Command command = Commands.sequence(

// );

// return new AutoRoutine("DSC", command,
// List.of(pathStartToDepot, pathDepotToAlignShoot, pathAlignShootToEndShoot,
// pathEndShootToClimb),
// startingPose);
// }

// public static AutoRoutine SC(Drivetrain drivetrain, Shooter shooter, Pivot
// pivot, Arm arm, Climber climber,
// AutoClimber autoClimber, Intake intake, Hopper hopper, Feeder feeder,
// ShotCalculator shotCalculator)
// throws IOException, ParseException {
// PathPlannerPath pathsS = PathPlannerPath.fromChoreoTrajectory("SC", 0);
// PathPlannerPath pathES = PathPlannerPath.fromChoreoTrajectory("SC", 1);
// PathPlannerPath pathSC = PathPlannerPath.fromChoreoTrajectory("SC", 2);

// Pose2d startingPose = pathsS.getStartingHolonomicPose().get();

// Supplier<ShotCalculator.ShotData> shotSupplier = () ->
// shotCalculator.getLatestShotData();

// Command command = Commands.sequence(

// );

// return new AutoRoutine("SC", command, List.of(pathsS, pathES, pathSC),
// startingPose);
// }

// public static AutoRoutine SCl(Drivetrain drivetrain, Shooter shooter, Pivot
// pivot, Arm arm, Climber climber,
// AutoClimber autoClimber, Intake intake, Hopper hopper, Feeder feeder,
// ShotCalculator shotCalculator)
// throws IOException, ParseException {
// PathPlannerPath pathStartToShoot =
// PathPlannerPath.fromChoreoTrajectory("SCl", 0);
// PathPlannerPath pathShootToClimb =
// PathPlannerPath.fromChoreoTrajectory("SCr", 1);

// Pose2d startingPose = pathStartToShoot.getStartingHolonomicPose().get();

// Supplier<ShotCalculator.ShotData> shotSupplier = () ->
// shotCalculator.getLatestShotData();

// Command command = Commands.sequence(

// );

// return new AutoRoutine("SCl", command, List.of(pathStartToShoot,
// pathShootToClimb),
// startingPose);
// }
// }
