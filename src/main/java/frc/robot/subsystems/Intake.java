package frc.robot.subsystems;

import java.util.function.Supplier;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.techhounds.houndutil.houndlib.subsystems.BaseIntake;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.Intake.Constants.*;
import frc.robot.subsystems.Intake.Constants.Voltage;

public class Intake extends SubsystemBase implements BaseIntake {
    public final class Constants {

        public static enum Voltage {
            NORMAL(7.0),
            REVERSE(-5.0);

            public final double value;

            private Voltage(double value) {
                this.value = value;
            }
        }
        
        public static final class INTAKE_MOTOR {
            private static final int CAN_ID = 9;
            private static final double CURRENT_LIMIT = 40.0;
            private static final InvertedValue INVERTED = InvertedValue.Clockwise_Positive;
        }
    }

    private TalonFX motor = new TalonFX(INTAKE_MOTOR.CAN_ID);
    private TalonFXConfiguration motorConfig = new TalonFXConfiguration();

    public Intake() {
        motor.setNeutralMode(NeutralModeValue.Brake);

        motorConfig.MotorOutput.Inverted = INTAKE_MOTOR.INVERTED;
        motorConfig.CurrentLimits.StatorCurrentLimit = Constants.INTAKE_MOTOR.CURRENT_LIMIT;
        motorConfig.CurrentLimits.StatorCurrentLimitEnable = true;

        motor.getConfigurator().apply(motorConfig);
    }

    /**
     * Runs intake at voltage -12 to 12
     * @param voltageSupplier
     * @return
     */
    public Command setVoltageCommand(Supplier<Voltage> voltageSupplier) {
        return startEnd (() ->{
            motor.setVoltage(voltageSupplier.get().value);
        }, () -> {
            stop();
        }).withName("Intake.setVoltageCommand");
        }


    public Command runRollersCommand() {
        return startEnd (() ->{
            System.out.println("Running rollers");
            motor.setVoltage(Voltage.NORMAL.value);
        }, () -> {
            stop();
        }).withName("Intake.runRollersCommand");
    }

    @Override
    public Command reverseRollersCommand() {
        return startEnd (() ->{
            System.out.println("Running rollers");
            motor.setVoltage(Voltage.REVERSE.value);
        }, () -> {
            stop();
        }).withName("Intake.runRollersCommand");
    }

    /**Sets the motor voltage to 0 
     * @return The command
    */
    public void stop(){
        motor.setVoltage(0.0);
    }


}