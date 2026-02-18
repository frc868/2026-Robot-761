package frc.robot;

import java.io.IOException;
import java.util.List;
import java.util.function.Supplier;

import com.pathplanner.lib.path.PathPlannerPath;
import com.techhounds.houndutil.houndauto.AutoRoutine;
import org.json.simple.parser.ParseException;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.*;
import static frc.robot.Autos.Constants.*;

public class Autos {
    public static final class Constants {
        public static final Pose2d AUTOCLIMB_XY = new Pose2d(
                Units.Meters.of(1.5252141952514648).in(Units.Meters),
                Units.Meters.of(3.201230525970459).in(Units.Meters),
                Rotation2d.fromDegrees(270));

        public static final Pose2d HC_POSE2D = new Pose2d(
                Units.Meters.of(2.2132718563079834).in(Units.Meters),
                Units.Meters.of(2.222071647644043).in(Units.Meters),
                Rotation2d.fromDegrees(0));
    }

    // H = Human
    // D = Depot
    // C = Climb
    // S = Shoot

    public static AutoRoutine HSCl(Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm, Climber climber,
            AutoClimber autoClimber, Intake intake, Hopper hopper, Feeder feeder, ShotCalculator shotCalculator)
            throws IOException, ParseException {
        PathPlannerPath pathStartToHuman = PathPlannerPath.fromChoreoTrajectory("HSC", 0);
        PathPlannerPath pathHumanToShoot = PathPlannerPath.fromChoreoTrajectory("HSC", 1);
        PathPlannerPath pathShootToClimb = PathPlannerPath.fromChoreoTrajectory("HSC", 2);

        Pose2d startingPose = pathStartToHuman.getStartingHolonomicPose().get();

        Supplier<ShotCalculator.ShotData> shotSupplier = () -> shotCalculator.getLatestShotData();

        Command command = Commands.sequence(
                // Start position to human player, deploy intake
                Commands.parallel(
                        drivetrain.followPathCommand(pathStartToHuman),
                        arm.moveToPositionCommand(() -> Arm.Constants.POSITION.DEPLOY)),
                // Let human player deloy balls
                Commands.waitSeconds(1.5),
                // drive to hub with preset 2d translation, shotcalculator for theta
                // shoot on the move during for velocity and angle of shooter
                // Move autoclimber to top
                Commands.deadline(
                        drivetrain.followPathCommand(pathHumanToShoot)
                                .alongWith(drivetrain
                                        .controlledRotateCommand(() -> shotCalculator.getLatestShotData().theta())),
                        hopper.flipVoltagesCommand(),
                        feeder.runRollersCommand(),
                        shooter.spinAtVelocityCommand(() -> shotSupplier.get().velocity()),
                        pivot.moveToArbitraryPositionCommand(() -> shotSupplier.get().angle()),
                        autoClimber.moveToPositionCommand(() -> AutoClimber.Constants.CLIMBER_POSITION.TOP)),
                // Move drivetrain to autoclimb position then climb
                Commands.sequence(
                        drivetrain.followPathCommand(pathShootToClimb),
                        autoClimber.moveToPositionCommand(() -> AutoClimber.Constants.CLIMBER_POSITION.HOLDCLIMB))

        );

        return new AutoRoutine("HSC", command, List.of(pathStartToHuman, pathHumanToShoot, pathShootToClimb),
                startingPose);
    }

    public static AutoRoutine DSCr(Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm, Climber climber,
            AutoClimber autoClimber, Intake intake, Hopper hopper, Feeder feeder, ShotCalculator shotCalculator)
            throws IOException, ParseException {
        PathPlannerPath pathStartToDepot = PathPlannerPath.fromChoreoTrajectory("DSC", 0);
        PathPlannerPath pathDepotToShoot = PathPlannerPath.fromChoreoTrajectory("DSC", 1);
        PathPlannerPath pathShootToClimb = PathPlannerPath.fromChoreoTrajectory("DSC", 2);

        Pose2d startingPose = pathStartToDepot.getStartingHolonomicPose().get();

        Supplier<ShotCalculator.ShotData> shotSupplier = () -> shotCalculator.getLatestShotData();

        Command command = Commands.sequence(
                // Start position to human player, deploy intake
                Commands.parallel(
                        drivetrain.followPathCommand(pathStartToDepot),
                        arm.moveToPositionCommand(() -> Arm.Constants.POSITION.DEPLOY)),
                // Let human player deloy balls
                Commands.waitSeconds(1.5),
                // drive to hub with preset 2d translation, shotcalculator for theta
                // shoot on the move during for velocity and angle of shooter
                // Move autoclimber to top
                Commands.deadline(
                        drivetrain.followPathCommand(pathDepotToShoot)
                                .alongWith(drivetrain
                                        .controlledRotateCommand(() -> shotCalculator.getLatestShotData().theta())),
                        hopper.flipVoltagesCommand(),
                        feeder.runRollersCommand(),
                        shooter.spinAtVelocityCommand(() -> shotSupplier.get().velocity()),
                        pivot.moveToArbitraryPositionCommand(() -> shotSupplier.get().angle()),
                        autoClimber.moveToPositionCommand(() -> AutoClimber.Constants.CLIMBER_POSITION.TOP)),
                // Move drivetrain to autoclimb position then climb
                Commands.sequence(
                        drivetrain.followPathCommand(pathShootToClimb),
                        autoClimber.moveToPositionCommand(() -> AutoClimber.Constants.CLIMBER_POSITION.HOLDCLIMB))

        );

        return new AutoRoutine("DSC", command, List.of(pathStartToDepot, pathDepotToShoot, pathShootToClimb),
                startingPose);
    }
    //TODO all of below is copy paste, but add shoot climb routine
    //TODO add only shoot routine for testing
    public static AutoRoutine SCl(Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm, Climber climber,
            AutoClimber autoClimber, Intake intake, Hopper hopper, Feeder feeder, ShotCalculator shotCalculator)
            throws IOException, ParseException {
        PathPlannerPath pathStartToDepot = PathPlannerPath.fromChoreoTrajectory("DSC", 0);
        PathPlannerPath pathDepotToShoot = PathPlannerPath.fromChoreoTrajectory("DSC", 1);
        PathPlannerPath pathShootToClimb = PathPlannerPath.fromChoreoTrajectory("DSC", 2);

        Pose2d startingPose = pathStartToDepot.getStartingHolonomicPose().get();

        Supplier<ShotCalculator.ShotData> shotSupplier = () -> shotCalculator.getLatestShotData();

        Command command = Commands.sequence(
                // Start position to human player, deploy intake
                Commands.parallel(
                        drivetrain.followPathCommand(pathStartToDepot),
                        arm.moveToPositionCommand(() -> Arm.Constants.POSITION.DEPLOY)),
                // Let human player deloy balls
                Commands.waitSeconds(1.5),
                // drive to hub with preset 2d translation, shotcalculator for theta
                // shoot on the move during for velocity and angle of shooter
                // Move autoclimber to top
                Commands.deadline(
                        drivetrain.followPathCommand(pathDepotToShoot)
                                .alongWith(drivetrain
                                        .controlledRotateCommand(() -> shotCalculator.getLatestShotData().theta())),
                        hopper.flipVoltagesCommand(),
                        feeder.runRollersCommand(),
                        shooter.spinAtVelocityCommand(() -> shotSupplier.get().velocity()),
                        pivot.moveToArbitraryPositionCommand(() -> shotSupplier.get().angle()),
                        autoClimber.moveToPositionCommand(() -> AutoClimber.Constants.CLIMBER_POSITION.TOP)),
                // Move drivetrain to autoclimb position then climb
                Commands.sequence(
                        drivetrain.followPathCommand(pathShootToClimb),
                        autoClimber.moveToPositionCommand(() -> AutoClimber.Constants.CLIMBER_POSITION.HOLDCLIMB))

        );

        return new AutoRoutine("SC", command, List.of(pathStartToDepot, pathDepotToShoot, pathShootToClimb),
                startingPose);
    }


}
