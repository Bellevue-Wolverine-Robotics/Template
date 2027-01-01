package frc.robot.commands;

import java.util.function.Supplier;

import org.wpilib.math.controller.PIDController;
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.math.trajectory.TrapezoidProfileSample;
import org.wpilib.system.Timer;
import org.wpilib.command2.Command;

import frc.robot.constants.AlignmentConstants;
import frc.robot.subsystems.SwerveSubsystem;

import static org.wpilib.units.Units.*;

public class AlignPoseCommand extends Command {
    private final PIDController xController = new PIDController(
        AlignmentConstants.TRANSLATIONAL_PID_KP,
        AlignmentConstants.TRANSLATIONAL_PID_KI,
        AlignmentConstants.TRANSLATIONAL_PID_KD
    );

    private final PIDController yController = new PIDController(
        AlignmentConstants.TRANSLATIONAL_PID_KP,
        AlignmentConstants.TRANSLATIONAL_PID_KI,
        AlignmentConstants.TRANSLATIONAL_PID_KD
    );

    private final ProfiledPIDController thetaController = new ProfiledPIDController(
        AlignmentConstants.ROTATIONAL_PID_KP,
        AlignmentConstants.ROTATIONAL_PID_KI,
        AlignmentConstants.ROTATIONAL_PID_KD,
        new TrapezoidProfile.Constraints(
            AlignmentConstants.MAXIMUM_ANGULAR_VELOCITY.in(RadiansPerSecond),
            AlignmentConstants.MAXIMUM_ANGULAR_ACCELERATION.in(RadiansPerSecondPerSecond)
        )
    );

    // Instead of profiling X and Y seperately, we profile the 1D velocity of the robot
    // We shouldn't control Y and X axises seperately because the robot velocity is the combination of both
    // We need to be able to control maximum velocity and maximum acceleration
    // So, we find the magnitute and angle of the velocity vector and profile the total magnitute instead
    private final TrapezoidProfile.Constraints translationalConstraints = new TrapezoidProfile.Constraints(
        AlignmentConstants.MAXIMUM_TRANSLATIONAL_VELOCITY.in(MetersPerSecond),
        AlignmentConstants.MAXIMUM_TRANSLATIONAL_ACCELERATION.in(MetersPerSecondPerSecond)
    );

    private final Timer timer = new Timer();
    private final SwerveSubsystem swerveSubsystem;
    private final Supplier<Pose2d> target;

    private Pose2d startPosition;
    private Pose2d endPosition;
    private Rotation2d direction;
    private TrapezoidProfile translationalProfile;

    public AlignPoseCommand(
        SwerveSubsystem swerveSubsystem,
        Supplier<Pose2d> target
    ) {
        this.swerveSubsystem = swerveSubsystem;
        this.target = target;

        xController.setTolerance(AlignmentConstants.TRANSLATIONAL_TOLERANCE.in(Meters));
        yController.setTolerance(AlignmentConstants.TRANSLATIONAL_TOLERANCE.in(Meters));
        thetaController.setTolerance(AlignmentConstants.ROTATIONAL_TOLERANCE.in(Radians));
        thetaController.enableContinuousInput(-Math.PI, Math.PI);

        addRequirements(swerveSubsystem);
    }

    @Override
    public void initialize() {
        startPosition = swerveSubsystem.getPosition();
        endPosition = target.get();

        Translation2d difference = endPosition.getTranslation().minus(
            startPosition.getTranslation()
        );

        direction = difference.getAngle().orElse(Rotation2d.ZERO);

        double totalDistance = difference.getNorm();
        ChassisVelocities currentVelocity = swerveSubsystem.getVelocity().toFieldRelative(startPosition.getRotation());

        // Calculate the iniital velocity in the direction we are travelling
        // This is the best I could do without including curves in the path
        // And this command is already overengineered enough just driving straight
        TrapezoidProfile.State currentState = new TrapezoidProfile.State(
            0.0,
            currentVelocity.vx * direction.getCos() + currentVelocity.vy * direction.getSin()
        );

        TrapezoidProfile.State goalState = new TrapezoidProfile.State(totalDistance, 0.0);

        translationalProfile = TrapezoidProfile.generate(translationalConstraints, currentState, goalState);

        // Prevent any sort of windup in the controllers
        thetaController.reset(
            swerveSubsystem.getPosition().getRotation().getRadians(),
            currentVelocity.omega
        );

        xController.reset();
        yController.reset();
        timer.restart();
    }

    @Override
    public void execute() {
        // Calculate the current state in the profile to get the target position
        // Remember this is the 1D position along the straight line path from the initial to target poses
        Pose2d currentPosition = swerveSubsystem.getPosition();
        TrapezoidProfileSample sample = translationalProfile.sampleAt(timer.get());

        // Use the angle and initial position to calculate the individual X and Y coordinates
        swerveSubsystem.drive(
            new ChassisVelocities(
                xController.calculate(
                    currentPosition.getX(),
                    startPosition.getX() + sample.position * direction.getCos()
                ) + sample.velocity * direction.getCos(),
                yController.calculate(
                    currentPosition.getY(),
                    startPosition.getY() + sample.position * direction.getSin()
                ) + sample.velocity * direction.getSin(),
                thetaController.calculate(currentPosition.getRotation().getRadians(), endPosition.getRotation().getRadians())
            ),
            false
        );
    }

    @Override
    public void end(boolean interrupted) {
        swerveSubsystem.drive(new ChassisVelocities(0.0, 0.0, 0.0), false);
    }

    @Override
    public boolean isFinished() {
        return (
            timer.get() > translationalProfile.duration()
            && xController.atSetpoint()
            && yController.atSetpoint()
            && thetaController.atGoal()
        );
    }
}
