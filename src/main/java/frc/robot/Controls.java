package frc.robot;

import java.util.function.Supplier;

import com.techhounds.houndutil.houndlib.oi.CommandVirpilJoystick;

import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import frc.robot.subsystems.ShotCalculator;
import frc.robot.subsystems.ShotCalculator.ShotData;
import frc.robot.subsystems.Drivetrain;

import frc.robot.subsystems.Shooter;
import frc.robot.subsystems.Pivot;

public class Controls {

    public static void configureControls(int port, Drivetrain drivetrain, Shooter shooter, Pivot pivot,
            ShotCalculator shotCalculator) {
        CommandVirpilJoystick joystick = new CommandVirpilJoystick(port);

        // Supplier<ShotData> shotSupplier = () -> shootOnTheMove(true, drivetrain,
        // shooter, pivot);
        // ShotData shotData = shotSupplier.get();

        drivetrain.teleopDriveCommand(
                () -> -joystick.getY(),
                () -> -joystick.getX(),
                () -> {
                    // If red button for sotm is on, run shot calculations and return theta
                    if (joystick.redButton().getAsBoolean()) {
                        ShotData shotData = shotCalculator.getLatestShotData();
                        double theta = shotData.theta().in(Units.Rotations);
                        return theta;
                    } else {
                        return -joystick.getTwist();
                    }
                });

        joystick.redButton().whileTrue(
                Commands.run(() -> {
                    ShotData shotData = shotCalculator.getLatestShotData();
                    shooter.spinAtVelocityCommand(() -> shotData.velocity());
                    pivot.moveToArbitraryPositionCommand(() -> shotData.angle());
                }, shooter, pivot));

    }

    public static void configureControlsShooterTesting(int port, Shooter shooter, Pivot pivot) {
        CommandXboxController controller = new CommandXboxController(port);

        shooter.setDefaultCommand(shooter.setOverridenSpeedCommand(() -> controller.getLeftY()));
        // controller.a().whileTrue(shooter.setVoltageCommand(Units.Volts.of(7)));
        // controller.b().whileTrue(shooter.setVoltageCommand(Units.Volts.of(4)));
        // controller.x().whileTrue(shooter.setVoltageCommand(Units.Volts.of(5)));
        // controller.y().whileTrue(shooter.setVoltageCommand(Units.Volts.of(6)));

        // controller.a().whileTrue(shooter.spinAtVelocityCommand(() -> Units.RotationsPerSecond.of(40)));
        // controller.b().whileTrue(shooter.spinAtVelocityCommand(() -> Units.RotationsPerSecond.of(50)));
        // controller.x().whileTrue(shooter.spinAtVelocityCommand(() -> Units.RotationsPerSecond.of(60)));
        // controller.y().whileTrue(shooter.spinAtVelocityCommand(() -> Units.RotationsPerSecond.of(70)));

        controller.b().whileTrue(shooter.spinAtVelocityCommand(() -> Units.RotationsPerSecond.of(50)));
        controller.x().whileTrue(shooter.spinAtVelocityCommand(() -> Units.RotationsPerSecond.of(60)));
        controller.y().whileTrue(shooter.spinAtVelocityCommand(() -> Units.RotationsPerSecond.of(70)));
        
        // //2V 10.7rpm
        // 4V 23.2rpm
        // 36.7rpm
        // 48.5rpm
        //controller.a().whileTrue(pivot.setOverridenSpeedCommand(() -> controller.getRightY()));
        //controller.b().whileTrue(pivot.setOverridenSpeedCommand(() -> controller.getRightY()));
        shooter.setDefaultCommand(pivot.setOverridenSpeedCommand(() ->controller.getRightY()));
        // controller.x().whileTrue(shooter.sysIdDynamic(Direction.kForward));
        // controller.y().whileTrue(shooter.sysIdQuasistatic(Direction.kReverse));
        /*
         * ontroller.a().whileTrue(shooter.setVoltageCommand(Units.Volts.of(4)));
         * controller.b().whileTrue(shooter.setVoltageCommand(Units.Volts.of(6)));
         * controller.x().whileTrue(shooter.setVoltageCommand(Units.Volts.of(8)));
         * controller.y().whileTrue(shooter.setVoltageCommand(Units.Volts.of(10)));
         * 
         * // shooter.setDefaultCommand(shooter.setOverridenSpeedCommand(() ->
         * // controller.getLeftY()));
         * pivot.setDefaultCommand(shooter.setOverridenSpeedCommand(() ->
         * controller.getLeftY()));
         * 
         * // controller.a().whileTrue(pivot.setOverridenSpeedCommand(() ->
         * // controller.getRightY()));
         * 
         * // controller.x().whileTrue(shooter.sysIdDynamic(Direction.kForward));
         * // controller.y().whileTrue(shooter.sysIdQuasistatic(Direction.kReverse));
         */

    }

    public static void configureControlsDriveTesting(int port, Drivetrain drivetrain, Shooter shooter, Pivot pivot) {
        CommandXboxController controller = new CommandXboxController(port);

        drivetrain.setDefaultCommand(drivetrain.teleopDriveCommand(
                () -> controller.getLeftX(),
                () -> controller.getLeftY(),
                () -> controller.getRightY()));

        // controller.x().toggleOnTrue(drivetrain.coastMotorsCommand());

        // TELEOP ON XBOX

        // drivetrain.basicTeleopCommand(
        // () -> -controller.getLeftY(),
        // () -> -controller.getLeftX(),
        // () -> -controller.getRightY()));

        // SYSID

        // controller.x().whileTrue(drivetrain.sysIdDriveQuasistaticCommand(Direction.kForward));
        // controller.y().whileTrue(drivetrain.sysIdDriveDynamicCommand(Direction.kReverse));
        // controller.b().whileTrue(drivetrain.sysIdSteerQuasistaticCommand(Direction.kReverse));
        // controller.a().whileTrue(drivetrain.sysIdSteerDynamicCommand(Direction.kForward));
    }
}
