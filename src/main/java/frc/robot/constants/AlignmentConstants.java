package frc.robot.constants;

import org.wpilib.units.measure.*;
import static org.wpilib.units.Units.*;

public class AlignmentConstants {
    public static final double TRANSLATIONAL_PID_KP = 5.0;
    public static final double TRANSLATIONAL_PID_KI = 0.0;
    public static final double TRANSLATIONAL_PID_KD = 0.15;

    public static final double ROTATIONAL_PID_KP = 5.0;
    public static final double ROTATIONAL_PID_KI = 0.0;
    public static final double ROTATIONAL_PID_KD = 0.15;

    public static final AngularVelocity MAXIMUM_ANGULAR_VELOCITY = DegreesPerSecond.of(360.0);
    public static final AngularAcceleration MAXIMUM_ANGULAR_ACCELERATION = DegreesPerSecondPerSecond.of(720.0);

    public static final LinearVelocity MAXIMUM_TRANSLATIONAL_VELOCITY = MetersPerSecond.of(4.0);
    public static final LinearAcceleration MAXIMUM_TRANSLATIONAL_ACCELERATION  = MetersPerSecondPerSecond.of(2.0);

    public static final Distance TRANSLATIONAL_TOLERANCE = Inches.of(1.0);
    public static final Angle ROTATIONAL_TOLERANCE = Degrees.of(1.0);
}
