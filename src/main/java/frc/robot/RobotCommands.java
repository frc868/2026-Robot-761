package frc.robot;

import java.util.function.Supplier;

import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.*;

public class RobotCommands {

    // example command for future
    public static Command alignTrenchCommand(Drivetrain drivetrain) {
        return Commands.sequence(
                drivetrain.driveToPoseCommand(null));

    }
    /**Runs everything needed except feeder for shooting using shot calculated values */
    public static Command prepShootCommand(Drivetrain drivetrain, Shooter shooter, Pivot pivot, Intake intake,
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
                        hopper.setOverridenSpeedCommand(() -> 0.6).withTimeout(1)).repeatedly());

    }
    /**Runs shooter, intake, and hopper mostly used for testing purposes */
    public static Command prepShootBasicCommand(Shooter shooter, Hopper hopper, Intake intake) {
        return Commands.parallel(
                shooter.spinAtVelocityCommand(() -> Units.RotationsPerSecond.of(35)),
                intake.runRollersCommand(),
                Commands.sequence(
                        hopper.setOverridenSpeedCommand(() -> 0.8).withTimeout(1),
                        hopper.setOverridenSpeedCommand(() -> 0.6).withTimeout(1)).repeatedly());
    }

    public static Command resetAllSubsystemsCommand(Climber climber, AutoClimber autoClimber, Arm arm, Pivot pivot) {
        return Commands.sequence(
                autoClimber.resetPositionCommand(),
                arm.resetPositionCommand(),
                pivot.resetPositionCommand());
    }

}
