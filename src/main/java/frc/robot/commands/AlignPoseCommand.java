package frc.robot.commands;

import java.util.function.Supplier;

import org.wpilib.math.controller.PIDController;
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.system.Timer;
import org.wpilib.command2.Command;

import frc.robot.constants.AlignmentConstants;
import frc.robot.subsystems.LEDSubsystem;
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

    private final TrapezoidProfile translationalProfile = new TrapezoidProfile(
        new TrapezoidProfile.Constraints(
            AlignmentConstants.MAXIMUM_TRANSLATIONAL_VELOCITY.in(MetersPerSecond),
            AlignmentConstants.MAXIMUM_TRANSLATIONAL_ACCELERATION.in(MetersPerSecondPerSecond)
        )
    );

    private final Timer timer = new Timer();
    private final SwerveSubsystem swerveSubsystem;
    private final LEDSubsystem ledSubsystem;
    private final Supplier<Pose2d> target;

    private Pose2d startPosition;
    private Pose2d endPosition;
    private Rotation2d direction;
    private TrapezoidProfile.State initialState;
    private TrapezoidProfile.State finalState;

    public AlignPoseCommand(
        SwerveSubsystem swerveSubsystem,
        LEDSubsystem ledSubsystem,
        Supplier<Pose2d> target
    ) {
        this.swerveSubsystem = swerveSubsystem;
        this.ledSubsystem = ledSubsystem;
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
        ChassisVelocities currentVelocity = swerveSubsystem.getVelocity();

        initialState = new TrapezoidProfile.State(0.0, 0.0);
        finalState = new TrapezoidProfile.State(totalDistance, 0.0);

        thetaController.reset(
            swerveSubsystem.getPosition().getRotation().getRadians(),
            currentVelocity.omega
        );

        
        xController.reset();
        yController.reset();
        timer.restart();
        ledSubsystem.setAligning(true);
    }

    @Override
    public void execute() {
        Pose2d currentPosition = swerveSubsystem.getPosition();
        TrapezoidProfile.State targetState = translationalProfile.calculate(timer.get(), initialState, finalState);

        swerveSubsystem.drive(
            new ChassisVelocities(
                xController.calculate(
                    currentPosition.getX(),
                    startPosition.getX() + targetState.position * direction.getCos()
                ),
                yController.calculate(
                    currentPosition.getY(),
                    startPosition.getY() + targetState.position * direction.getSin()
                ),
                thetaController.calculate(currentPosition.getRotation().getRadians(), endPosition.getRotation().getRadians())
            ),
            false
        );
    }

    @Override
    public void end(boolean interrupted) {
        ledSubsystem.setAligning(false);
    }

    @Override
    public boolean isFinished() {
        return (
            timer.get() > translationalProfile.timeLeftUntil(initialState, finalState)
            && xController.atSetpoint()
            && yController.atSetpoint()
            && thetaController.atGoal()
        );
    }
}
