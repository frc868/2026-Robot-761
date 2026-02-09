package frc.robot.subsystems;

import com.techhounds.houndutil.houndlib.leds.BaseLEDSection;

import edu.wpi.first.wpilibj.AddressableLED;
import edu.wpi.first.wpilibj.AddressableLEDBuffer;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

/**
 * Simple LED section implementation using WPILib AddressableLED.
 * Defaults to PWM port 0; change as needed in the constructor.
 * The section covers indices [start, end] inclusive.
 */
public class LEDs extends SubsystemBase implements BaseLEDSection {
    public final class Constants {
        public static final int START = 0;
        public static final int END = 5;
        public static final boolean INVERTED = false;
        public static final int PORT = 0;
    }


    private final AddressableLED led;
    private final AddressableLEDBuffer buffer;
    private final int startIdx;
    private final int endIdx;
    private final boolean inverted;

    /**
     * Default constructor. Adjust start/end/inverted or PWM port as needed
     * PWM port: 0
     */
    public LEDs() {
        this(0, 96, false, 0);
    }

    /**
     * Create an LEDs section.
     @param start
     @param end
     @param inverted
     @param pwmPort  
     */
    public LEDs(int start, int end, boolean inverted, int pwmPort) {
        if (start < 0 || end < start) {
            throw new IllegalArgumentException("Invalid start/end for LED section");
        }
        this.startIdx = start;
        this.endIdx = end;
        this.inverted = inverted;

        int totalLength = end + 1; // buffer length must cover highest index
        this.led = new AddressableLED(pwmPort);
        this.buffer = new AddressableLEDBuffer(totalLength);
        this.led.setLength(this.buffer.getLength());
        clear();
        this.led.start();
    }

    /**
     * Set RGB color for the entire section
     *
     * @param r red 0-255
     * @param g green 0-255
     * @param b blue 0-255
     */
    public void setColor(int r, int g, int b) {
        for (int i = 0; i < length(); i++) {
            int idx = startIdx + (inverted ? (length() - 1 - i) : i);
            buffer.setRGB(idx, r, g, b);
        }
        led.setData(buffer);
    }

    /**
     * Clear (turn off) the section.
     */
    public void clear() {
        for (int i = startIdx; i <= endIdx; i++) {
            buffer.setRGB(i, 0, 0, 0);
        }
        led.setData(buffer);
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
    public int length() {
        return endIdx - startIdx + 1;
    }

    @Override
    public boolean inverted() {
        return inverted;
    }

    @Override
    public void periodic() {
    }
}
