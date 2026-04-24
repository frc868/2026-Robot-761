package frc.robot.subsystems;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.function.Consumer;

import com.techhounds.houndutil.houndlog.annotations.LoggedObject;

import edu.wpi.first.wpilibj.AddressableLED;
import edu.wpi.first.wpilibj.AddressableLEDBuffer;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Notifier;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import static com.techhounds.houndutil.houndlib.leds.LEDPatterns.*;
import com.techhounds.houndutil.houndlib.leds.BaseLEDSection;

@SuppressWarnings("unused")

/**
 * Simple LED section implementation using WPILib AddressableLED.
 * Defaults to PWM port 0; change as needed in the constructor.
 * The section covers indices [start, end] inclusive.
 */
@LoggedObject
public class LEDs extends SubsystemBase {
    public static enum LEDSection implements BaseLEDSection {
        // TODO Not finished will have more LEDS
        // Note values can be intertwined, doesn't have to be a just sections, mix and
        // mash section indexes
        HOPPER_LEFT(0, 25, false),
        HOPPER_RIGHT(26, 50, false),
        ALL(0, 50, true);

        private final int startIdx;
        private final int endIdx;
        private final boolean inverted;

        private LEDSection(int startIdx, int endIdx, boolean inverted) {
            this.startIdx = startIdx;
            this.endIdx = endIdx;
            this.inverted = inverted;
        }

        private LEDSection(int startIdx, int endIdx) {
            this(startIdx, endIdx, false);
        }

        @Override
        public int start() {
            return startIdx;
        }

        @Override
        public int end() {
            return endIdx;
        }

        @Override
        public boolean inverted() {
            return inverted;
        }

        @Override
        public int length() {
            return endIdx - startIdx + 1;
        }
    }

    public static final int PORT = 6;
    public static final int LENGTH = 50;
    public static final List<LEDState> DEFAULT_STATES = List.of(LEDState.FIRE);

    private AddressableLED leds = new AddressableLED(6);
    private AddressableLEDBuffer buffer = new AddressableLEDBuffer(LENGTH);
    /** Notifier thread for displaying when the robot code is initializing. */
    private final Notifier loadingNotifier;

    private List<LEDState> activeLEDStates = new ArrayList<>();
    private final Drivetrain drivetrain;

    public enum LEDState {
        // States
        READY_TO_SHOOT(// make it green
                breathe(Color.kRed, 3, 0, 255, LEDSection.HOPPER_LEFT),
                breathe(Color.kRed, 3, 0, 255, LEDSection.HOPPER_RIGHT)),
        AUTO_SHOOT_DISABLED(),

        // STATUSES
        CALIB(// Will have more colors for the different sections
                solid(Color.kRed, LEDSection.HOPPER_LEFT),

                solid(Color.kYellow, LEDSection.HOPPER_LEFT),
                solid(Color.kRed, LEDSection.HOPPER_RIGHT)),

        MANUAL_DRIVING_OVERRIDE(
                breathe(Color.kRed, 0.5, 0, 255, LEDSection.HOPPER_LEFT),
                breathe(Color.kRed, 0.5, 0, 255, LEDSection.HOPPER_RIGHT)),
        LOCK_TO_LINE_OVERRIDE(
                breathe(Color.kYellow, 0.5, 0, 255, LEDSection.HOPPER_LEFT),
                breathe(Color.kYellow, 0.5, 0, 255, LEDSection.HOPPER_RIGHT)),

        HOUNDBRIAN_CLICK(solid(Color.kYellow, LEDSection.ALL)),

        // Will have more Uninitialized things bc we haven't finished all the sections
        DRIVETRAIN_UNINITIALIZED(
                breathe(Color.kRed, 3, 0, 255, LEDSection.HOPPER_LEFT),
                breathe(Color.kRed, 3, 0, 255, LEDSection.HOPPER_RIGHT)),

        READY_TO_SCORE(solid(Color.kGreen, LEDSection.ALL)),

        // PATTERNS
        FIRE(
                fire2012Palette(0.8, 0.4,
                        List.of(Color.kBlack, Color.kDarkBlue, Color.kBlue, Color.kGreen,
                                Color.kLightGreen,
                                Color.kWhite),
                        LEDSection.HOPPER_LEFT),
                fire2012Palette(0.8, 0.4,
                        List.of(Color.kBlack, Color.kDarkBlue, Color.kBlue, Color.kGreen,
                                Color.kLightGreen,
                                Color.kWhite),
                        LEDSection.HOPPER_RIGHT)),

        GOLD_WAVE(wave(new Color("#FBBF05"), 25, 10, 50, 150, LEDSection.ALL));

        private List<Consumer<AddressableLEDBuffer>> bufferConsumers;

        @SafeVarargs
        private LEDState(Consumer<AddressableLEDBuffer>... bufferConsumer) {
            this.bufferConsumers = Arrays.asList(bufferConsumer);
        }
    }

    /**
     * Initializes the LEDs.
     */
    public LEDs(Drivetrain drivetrain) {
        leds.setLength(LENGTH);
        leds.setData(buffer);
        leds.start();

        this.drivetrain = drivetrain;

        loadingNotifier = new Notifier(() -> updateLoadingLEDs());
        loadingNotifier.startPeriodic(0.02);

        setDefaultCommand(requestStateCommand(LEDState.FIRE));
    }

    /**
     * Creates a command that requests a specific LED state to be active. When
     * the command is cancelled, the state will no longer be active.
     * 
     * @param state the state to request
     * @return the command
     */
    public Command requestStateCommand(LEDState state) {
        return Commands.run(() -> activeLEDStates.add(state)).ignoringDisable(true).withName("leds.requestState");
    }

    /**
     * Creates a command that updates the LED buffer with the contents of the
     * current LED states.
     * 
     * @return the update buffer command
     */
    public Command updateBufferCommand() {
        return run(() -> updateLEDs()).ignoringDisable(true).withName("leds.updateBuffer");
    }

    /**
     * Updates the LED buffer based on active states.
     */
    private void updateLEDs() {
        loadingNotifier.stop();
        clear();

        if (DriverStation.isDisabled()) {
            activeLEDStates.addAll(DEFAULT_STATES);
        }

        activeLEDStates.sort((s1, s2) -> s2.ordinal() - s1.ordinal());
        activeLEDStates.forEach(state -> {
            state.bufferConsumers.forEach(consumer -> consumer.accept(buffer));

            // if (state == LEDState.ALGAE_DETECTOR) {

            // }
        });

        leds.setData(buffer);
        activeLEDStates.clear();
    }

    public void clear() {
        for (int i = 0; i < buffer.getLength(); i++) {
            buffer.setLED(i, Color.kBlack);
        }
    }

    /**
     * Updates the LEDs to indicate loading state.
     */
    private void updateLoadingLEDs() {
        synchronized (this) {
            breathe(Color.kWhite, 3, 0, 255, LEDSection.ALL).accept(buffer);
            leds.setData(buffer);
        }
    }
}
