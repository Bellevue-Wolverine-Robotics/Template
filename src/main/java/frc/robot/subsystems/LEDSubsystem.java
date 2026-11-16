package frc.robot.subsystems;

import org.wpilib.hardware.led.AddressableLED;
import org.wpilib.hardware.led.AddressableLEDBuffer;
import org.wpilib.driverstation.RobotState;
import org.wpilib.hardware.led.LEDPattern;
import org.wpilib.util.Color;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SubsystemBase;
import frc.robot.constants.LEDConstants;
import static org.wpilib.units.Units.Seconds;

import org.wpilib.epilogue.Logged;

public class LEDSubsystem extends SubsystemBase {
    private final AddressableLED led;
    private final AddressableLEDBuffer ledBuffer;

    @Logged(name="Aligning")
    private boolean aligning = false;

    public LEDSubsystem() {
        led = new AddressableLED(LEDConstants.SMART_IO_PORT);
        ledBuffer = new AddressableLEDBuffer(LEDConstants.LENGTH);

        led.setLength(ledBuffer.getLength());
        led.setData(ledBuffer);
    }

    public Command setAligningCommand() {
        return Commands.run(
            () -> aligning = true
        ).finallyDo(() -> aligning = false).withName("Set Aligning LEDs");
    }

    private void setPattern(LEDPattern pattern) {
        pattern.applyTo(ledBuffer);
        led.setData(ledBuffer);
    }

    private void setBlueYellow() {
        LEDPattern gradient = LEDPattern.gradient(LEDPattern.GradientType.CONTINUOUS, Color.YELLOW, Color.BLUE);
        gradient.applyTo(ledBuffer);
        led.setData(ledBuffer);
    }

    @Override
    public void periodic() {
        if (RobotState.isDisabled()) {
            setBlueYellow();
            return;
        }

        LEDPattern basePattern = LEDPattern.solid(Color.GREEN);

        if (aligning) {
            setPattern(basePattern.blink(Seconds.of(0.5)));
        } else {
            setPattern(basePattern);
        }
    }
}
