package frc.robot;

import java.io.IOException;
import java.nio.file.Path;
import java.nio.file.Paths;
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
import static frc.robot.subsystems.AutoClimber.Constants.*;
import static frc.robot.subsystems.Arm.Constants.*;

public class Autos {

    // H = Human
    // D = Depot
    // C = Climb
    // S = Shoot
    public static AutoRoutine Test(Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm, Climber climber,
            AutoClimber autoClimber, Intake intake, Hopper hopper, Feeder feeder,
            ShotCalculator shotCalculator)
            throws IOException, ParseException {
        PathPlannerPath pathStartToShoot = PathPlannerPath.fromChoreoTrajectory("Test", 0);
        PathPlannerPath pathAlignShootToEndShoot = PathPlannerPath.fromChoreoTrajectory("Test", 1);

        Pose2d startingPose = pathStartToShoot.getStartingHolonomicPose().get();

        Supplier<ShotCalculator.ShotData> shotSupplier = () -> shotCalculator.getLatestShotData();

        Command command = Commands.sequence(
                drivetrain.followPathCommand(pathStartToShoot),

                Commands.deadline(
                        drivetrain.followPathCommand(pathAlignShootToEndShoot)
                                .alongWith(drivetrain
                                        .controlledRotateCommand(
                                                () -> shotCalculator
                                                        .getLatestShotData()
                                                        .theta())),
                        hopper.flipVoltagesCommand(),
                        feeder.runRollersCommand(),
                        shooter.spinAtVelocityCommand(() -> shotSupplier.get().velocity()),
                        pivot.moveToArbitraryPositionCommand(() -> shotSupplier.get().angle()),
                        autoClimber.moveToPositionCommand(() -> CLIMBER_POSITION.TOP)));

        return new AutoRoutine("Test", command,
                List.of(pathStartToShoot, pathAlignShootToEndShoot),
                startingPose);
    }

    public static AutoRoutine HSCl(Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm, Climber climber,
            AutoClimber autoClimber, Intake intake, Hopper hopper, Feeder feeder,
            ShotCalculator shotCalculator)
            throws IOException, ParseException {
        PathPlannerPath pathStartToHuman = PathPlannerPath.fromChoreoTrajectory("HSC", 0);
        PathPlannerPath pathHumanToAlignShoot = PathPlannerPath.fromChoreoTrajectory("HSC", 1);
        PathPlannerPath pathAlignShootToEndShoot = PathPlannerPath.fromChoreoTrajectory("HSC", 2);
        PathPlannerPath pathEndShootToClimb = PathPlannerPath.fromChoreoTrajectory("HSC", 3);

        Pose2d startingPose = pathStartToHuman.getStartingHolonomicPose().get();

        Supplier<ShotCalculator.ShotData> shotSupplier = () -> shotCalculator.getLatestShotData();

        Command command = Commands.sequence(
                // Start position to human player, deploy intake
                Commands.parallel(
                        drivetrain.followPathCommand(pathStartToHuman),
                        arm.moveToPositionCommand(() -> POSITION.DEPLOY)),
                // Let human player deloy balls
                Commands.waitSeconds(1.5),
                // drive to hub with preset 2d translation, shotcalculator for theta
                // shoot on the move during for velocity and angle of shooter
                // Move autoclimber to top
                drivetrain.followPathCommand(pathHumanToAlignShoot),

                Commands.deadline(
                        drivetrain.followPathCommand(pathAlignShootToEndShoot)
                                .alongWith(drivetrain
                                        .controlledRotateCommand(
                                                () -> shotCalculator
                                                        .getLatestShotData()
                                                        .theta())),
                        hopper.flipVoltagesCommand(),
                        feeder.runRollersCommand(),
                        shooter.spinAtVelocityCommand(() -> shotSupplier.get().velocity()),
                        pivot.moveToArbitraryPositionCommand(() -> shotSupplier.get().angle()),
                        autoClimber.moveToPositionCommand(() -> CLIMBER_POSITION.TOP)),
                // Move drivetrain to autoclimb position then climb
                Commands.sequence(
                        drivetrain.followPathCommand(pathEndShootToClimb),
                        drivetrain.wheelLockCommand(),
                        autoClimber.moveToPositionCommand(() -> CLIMBER_POSITION.HOLDCLIMB))

        );

        return new AutoRoutine("HSC", command,
                List.of(pathStartToHuman, pathHumanToAlignShoot, pathAlignShootToEndShoot, pathEndShootToClimb),
                startingPose);
    }

    public static AutoRoutine DSCr(Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm, Climber climber,
            AutoClimber autoClimber, Intake intake, Hopper hopper, Feeder feeder,
            ShotCalculator shotCalculator)
            throws IOException, ParseException {
        PathPlannerPath pathStartToDepot = PathPlannerPath.fromChoreoTrajectory("DSC", 0);
        PathPlannerPath pathDepotToAlignShoot = PathPlannerPath.fromChoreoTrajectory("DSC", 1);
        PathPlannerPath pathAlignShootToEndShoot = PathPlannerPath.fromChoreoTrajectory("DSC", 2);
        PathPlannerPath pathEndShootToClimb = PathPlannerPath.fromChoreoTrajectory("DSC", 3);

        Pose2d startingPose = pathStartToDepot.getStartingHolonomicPose().get();

        Supplier<ShotCalculator.ShotData> shotSupplier = () -> shotCalculator.getLatestShotData();

        Command command = Commands.sequence(
                // Start position to human player, deploy intake
                Commands.parallel(
                        drivetrain.followPathCommand(pathStartToDepot),
                        arm.moveToPositionCommand(() -> Arm.Constants.POSITION.DEPLOY)),
                // Let human player deloy balls
                Commands.waitSeconds(1.5),

                drivetrain.followPathCommand(pathDepotToAlignShoot),
                // drive to hub with preset 2d translation, shotcalculator for theta
                // shoot on the move during for velocity and angle of shooter
                // Move autoclimber to top
                Commands.deadline(
                        drivetrain.followPathCommand(pathAlignShootToEndShoot)
                                .alongWith(drivetrain
                                        .controlledRotateCommand(
                                                () -> shotCalculator
                                                        .getLatestShotData()
                                                        .theta())),
                        hopper.flipVoltagesCommand(),
                        feeder.runRollersCommand(),
                        shooter.spinAtVelocityCommand(() -> shotSupplier.get().velocity()),
                        pivot.moveToArbitraryPositionCommand(() -> shotSupplier.get().angle()),
                        autoClimber.moveToPositionCommand(() -> CLIMBER_POSITION.TOP)),
                // Move drivetrain to autoclimb position then climb
                Commands.sequence(
                        drivetrain.followPathCommand(pathEndShootToClimb),
                        autoClimber.moveToPositionCommand(() -> CLIMBER_POSITION.HOLDCLIMB))

        );

        return new AutoRoutine("DSC", command, List.of(pathStartToDepot, pathDepotToAlignShoot, pathAlignShootToEndShoot, pathEndShootToClimb),
                startingPose);
    }

    public static AutoRoutine SC(Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm, Climber climber,
            AutoClimber autoClimber, Intake intake, Hopper hopper, Feeder feeder,
            ShotCalculator shotCalculator)
            throws IOException, ParseException {
        PathPlannerPath pathStartToShoot = PathPlannerPath.fromChoreoTrajectory("SC", 0);
        PathPlannerPath pathShootToClimb = PathPlannerPath.fromChoreoTrajectory("SC", 1);

        Pose2d startingPose = pathStartToShoot.getStartingHolonomicPose().get();

        Supplier<ShotCalculator.ShotData> shotSupplier = () -> shotCalculator.getLatestShotData();

        Command command = Commands.sequence(
                // Start position to human player, deploy intake

                Commands.deadline(
                        drivetrain.followPathCommand(pathStartToShoot)
                                .alongWith(drivetrain
                                        .controlledRotateCommand(
                                                () -> shotCalculator
                                                        .getLatestShotData()
                                                        .theta())),
                        hopper.flipVoltagesCommand(),
                        feeder.runRollersCommand(),
                        shooter.spinAtVelocityCommand(() -> shotSupplier.get().velocity()),
                        pivot.moveToArbitraryPositionCommand(() -> shotSupplier.get().angle()),
                        autoClimber.moveToPositionCommand(() -> CLIMBER_POSITION.UNDERBAR)),
                // Move drivetrain to autoclimb position then climb
                Commands.sequence(
                        drivetrain.followPathCommand(pathShootToClimb),

                        autoClimber.moveToPositionCommand(() -> CLIMBER_POSITION.HOLDCLIMB)) // TOMMY WAS HERE AND CODED
                                                                                             // SO MUCH
        );

        return new AutoRoutine("SC", command, List.of(pathStartToShoot, pathShootToClimb),
                startingPose);
    }

    public static AutoRoutine SCl(Drivetrain drivetrain, Shooter shooter, Pivot pivot, Arm arm, Climber climber,
            AutoClimber autoClimber, Intake intake, Hopper hopper, Feeder feeder,
            ShotCalculator shotCalculator)
            throws IOException, ParseException {
        PathPlannerPath pathStartToShoot = PathPlannerPath.fromChoreoTrajectory("SCl", 0);
        PathPlannerPath pathShootToClimb = PathPlannerPath.fromChoreoTrajectory("SCr", 1);

        Pose2d startingPose = pathStartToShoot.getStartingHolonomicPose().get();

        Supplier<ShotCalculator.ShotData> shotSupplier = () -> shotCalculator.getLatestShotData();

        Command command = Commands.sequence(
                // Start position to human player, deploy intake

                Commands.deadline(
                        drivetrain.followPathCommand(pathStartToShoot)
                                .alongWith(drivetrain
                                        .controlledRotateCommand(
                                                () -> shotCalculator
                                                        .getLatestShotData()
                                                        .theta())),
                        hopper.flipVoltagesCommand(),
                        feeder.runRollersCommand(),
                        shooter.spinAtVelocityCommand(() -> shotSupplier.get().velocity()),
                        pivot.moveToArbitraryPositionCommand(() -> shotSupplier.get().angle()),
                        autoClimber.moveToPositionCommand(() -> CLIMBER_POSITION.UNDERBAR)),
                // Move drivetrain to autoclimb position then climb
                Commands.sequence(
                        drivetrain.followPathCommand(pathShootToClimb),

                        autoClimber.moveToPositionCommand(() -> CLIMBER_POSITION.HOLDCLIMB)) // TOMMY WAS HERE AND CODED
                                                                                             // SO MUCH
        );

        return new AutoRoutine("SCl", command, List.of(pathStartToShoot, pathShootToClimb),
                startingPose);
    }
}
