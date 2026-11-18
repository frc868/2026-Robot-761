
package frc.robot.subsystems;

import edu.wpi.first.wpilibj.AddressableLED;
import edu.wpi.first.wpilibj.AddressableLEDBuffer;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class LEDs extends SubsystemBase {

    private final AddressableLED led;
    private final AddressableLEDBuffer buffer;
    private final int length;

    public enum Mode {
        OFF,
        SOLID,
        BLINK,
        RAINBOW
    }

    private Mode mode = Mode.OFF;

    // Solid color
    private int red, green, blue;

    // Blinking
    private double blinkInterval = 0.5;
    private double lastBlinkTime = 0;
    private boolean blinkState = false;

    // Rainbow
    private int rainbowHue = 0;

    public LEDs(int port, int length) {
        this.length = length;

        led = new AddressableLED(port);
        buffer = new AddressableLEDBuffer(length);

        led.setLength(length);
        led.setData(buffer);
        led.start();
    }

    // =========================
    // LED CONTROL
    // =========================

    public void setOff() {
        mode = Mode.OFF;
        setAll(0, 0, 0);
        led.setData(buffer);
    }

    public void setSolid(int r, int g, int b) {
        mode = Mode.SOLID;

        red = clamp(r);
        green = clamp(g);
        blue = clamp(b);

        setAll(red, green, blue);
        led.setData(buffer);
    }

    public void setBlink(int r, int g, int b, double interval) {
        mode = Mode.BLINK;

        red = clamp(r);
        green = clamp(g);
        blue = clamp(b);

        blinkInterval = Math.max(0.02, interval);
        lastBlinkTime = Timer.getFPGATimestamp();
        blinkState = true;

        setAll(red, green, blue);
        led.setData(buffer);
    }

    public void setRainbow() {
        mode = Mode.RAINBOW;
        rainbowHue = 0;
    }

    // =========================
    // COMMANDS
    // =========================

    public Command solidCommand(int r, int g, int b) {
        return Commands.runOnce(
            () -> setSolid(r, g, b), this
        ).ignoringDisable(true);
    }

    public Command offCommand() {
        return Commands.runOnce(
            this::setOff, this
        ).ignoringDisable(true);
    }

    public Command blinkCommand(int r, int g, int b, double interval) {
        return Commands.startEnd(
            () -> setBlink(r, g, b, interval),
            this::setOff,
            this
        ).ignoringDisable(true);
    }

    public Command rainbowCommand() {
        return Commands.startEnd(
            this::setRainbow,
            this::setOff,
            this
        ).ignoringDisable(true);
    }

    // =========================
    // PERIODIC
    // =========================

    @Override
    public void periodic() {
        switch (mode) {
            case OFF:
            case SOLID:
                break;

            case BLINK:
                updateBlink();
                break;

            case RAINBOW:
                updateRainbow();
                break;
        }
    }

    // =========================
    // ANIMATIONS
    // =========================

    private void updateBlink() {
        double time = Timer.getFPGATimestamp();

        if (time - lastBlinkTime >= blinkInterval) {
            blinkState = !blinkState;
            lastBlinkTime = time;

            if (blinkState) {
                setAll(red, green, blue);
            } else {
                setAll(0, 0, 0);
            }

            led.setData(buffer);
        }
    }

    private void updateRainbow() {
        for (int i = 0; i < length; i++) {
            int hue = (rainbowHue + (i * 180 / length)) % 180;
            buffer.setHSV(i, hue, 255, 128);
        }

        rainbowHue = (rainbowHue + 3) % 180;

        led.setData(buffer);
    }

    // =========================
    // HELPERS
    // =========================

    private void setAll(int r, int g, int b) {
        for (int i = 0; i < length; i++) {
            buffer.setRGB(i, r, g, b);
        }
    }

    private int clamp(int value) {
        return Math.max(0, Math.min(255, value));
    }
}
