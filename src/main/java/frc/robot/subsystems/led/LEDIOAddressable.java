package frc.robot.subsystems.led;

import org.wpilib.hardware.led.AddressableLED;
import org.wpilib.hardware.led.AddressableLEDBuffer;

public class LEDIOAddressable implements LEDIO {
    private final AddressableLED led;
    private final AddressableLEDBuffer buffer;
    private final int length;
    private boolean connected = true;

    public LEDIOAddressable(int port, int length) {
        this.length = length;
        led = new AddressableLED(port);
        buffer = new AddressableLEDBuffer(length);
        led.setLength(length);
        led.setData(buffer);

    }

    @Override
    public void setRGB(int index, int r, int g, int b) {
        if (index >= 0 && index < length) {
            buffer.setRGB(index, r, g, b);
        }
    }

    @Override
    public void setAllRGB(int r, int g, int b) {
        for (int i = 0; i < length; i++) {
            buffer.setRGB(i, r, g, b);
        }
    }

    @Override
    public void setData() {
        led.setData(buffer);
    }

    @Override
    public int getLength() {
        return length;
    }
}
