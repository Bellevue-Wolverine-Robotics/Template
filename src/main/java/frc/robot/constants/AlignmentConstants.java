package frc.robot.constants;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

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

    public static final Distance MINIMUM_TRAJECTORY_DISTANCE = Meters.of(0.5);
    public static final LinearVelocity STARTING_VELOCITY_TOLERANCE = MetersPerSecond.of(0.1);

    public static final Pose2d POSITION_TOLERANCE = new Pose2d(
        new Translation2d(Inches.of(1.0), Inches.of(1.0)),
        new Rotation2d(Degrees.of(5.0))
    );
}
