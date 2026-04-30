package frc.robot.subsystems;

import edu.wpi.first.wpilibj.AddressableLED;
import edu.wpi.first.wpilibj.AddressableLEDBuffer;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class LEDs extends SubsystemBase {

    private final AddressableLED led;
    private final AddressableLEDBuffer buffer;

    private int length;
    private Mode currentMode = Mode.OFF;

    private double lastToggleTime = 0;
    private boolean blinkState = false;

    private int rainbowHue = 0;

    public enum Mode {
        OFF,
        SOLID,
        BLINK,
        RAINBOW
    }

    public LEDs(int port, int length) {
        this.length = length;

        led = new AddressableLED(port);
        buffer = new AddressableLEDBuffer(length);

        led.setLength(length);
        led.setData(buffer);
        led.start();
    }

    // =========================
    // PUBLIC CONTROL METHODS
    // =========================

    public void setOff() {
        currentMode = Mode.OFF;
    }

    public void setSolid(int r, int g, int b) {
        currentMode = Mode.SOLID;
        for (int i = 0; i < length; i++) {
            buffer.setRGB(i, r, g, b);
        }
        led.setData(buffer);
    }

    public void setBlink(int r, int g, int b, double intervalSeconds) {
        currentMode = Mode.BLINK;
        this.blinkR = r;
        this.blinkG = g;
        this.blinkB = b;
        this.blinkInterval = intervalSeconds;
    }

    public void setRainbow() {
        currentMode = Mode.RAINBOW;
    }

    // =========================
    // INTERNAL STATE FOR MODES
    // =========================

    private int blinkR, blinkG, blinkB;
    private double blinkInterval = 0.5;

    // =========================
    // PERIODIC LOOP
    // =========================

    @Override
    public void periodic() {
        switch (currentMode) {
            case OFF:
                setAllRGB(0, 0, 0);
                break;

            case SOLID:
                // already set, do nothing
                break;

            case BLINK:
                handleBlink();
                break;

            case RAINBOW:
                handleRainbow();
                break;
        }

        led.setData(buffer);
    }

    // =========================
    // MODE IMPLEMENTATIONS
    // =========================

    private void handleBlink() {
        double time = Timer.getFPGATimestamp();

        if (time - lastToggleTime > blinkInterval) {
            blinkState = !blinkState;
            lastToggleTime = time;
        }

        if (blinkState) {
            setAllRGB(blinkR, blinkG, blinkB);
        } else {
            setAllRGB(0, 0, 0);
        }
    }

    private void handleRainbow() {
        for (int i = 0; i < length; i++) {
            int hue = (rainbowHue + (i * 180 / length)) % 180;
            buffer.setHSV(i, hue, 255, 128);
        }

        rainbowHue = (rainbowHue + 3) % 180;
    }

    // =========================
    // HELPER
    // =========================

    private void setAllRGB(int r, int g, int b) {
        for (int i = 0; i < length; i++) {
            buffer.setRGB(i, r, g, b);
        }
    }
}