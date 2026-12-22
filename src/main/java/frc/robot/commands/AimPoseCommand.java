package frc.robot.commands;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.command2.Command;
import frc.robot.constants.AimingConstants;
import frc.robot.subsystems.SwerveSubsystem;

import static org.wpilib.units.Units.*;

public class AimPoseCommand extends Command {
    private final PIDController thetaController = new PIDController(
        AimingConstants.ROTATIONAL_PID_KP,
        AimingConstants.ROTATIONAL_PID_KI,
        AimingConstants.ROTATIONAL_PID_KD
    );

    private final SwerveSubsystem swerveSubsystem;
    private final Supplier<Pose2d> target;
    private final DoubleSupplier x;
    private final DoubleSupplier y;

    public AimPoseCommand(
        SwerveSubsystem swerveSubsystem,
        Supplier<Pose2d> target,
        DoubleSupplier x,
        DoubleSupplier y
    ) {
        this.swerveSubsystem = swerveSubsystem;
        this.target = target;
        this.x = x;
        this.y = y;
        addRequirements(swerveSubsystem);

        thetaController.setTolerance(AimingConstants.ROTATIONAL_TOLERANCE.in(Radians));
        thetaController.enableContinuousInput(-Math.PI, Math.PI);
    }

    @Override
    public void initialize() {
        // PIDController assumes you call the calculate method every cycle
        // In this case, it hasn't been called in a while, so the derivative calculations break
        thetaController.reset();
    }

    @Override
    public void execute() {
        Pose2d currentPosition = swerveSubsystem.getPosition();
        Translation2d difference = target.get().getTranslation().minus(currentPosition.getTranslation());

        double currentHeading = currentPosition.getRotation().getRadians();
        double desiredHeading = difference.getAngle().orElse(currentPosition.getRotation()).getRadians();
        double thetaVelocity = thetaController.calculate(currentHeading, desiredHeading);

        if (thetaController.atSetpoint() && x.getAsDouble() == 0 && y.getAsDouble() == 0) {
            swerveSubsystem.brake();
        } else {
            swerveSubsystem.drive(
                new ChassisVelocities(
                    swerveSubsystem.scaleTranslationalDutyCycle(x),
                    swerveSubsystem.scaleTranslationalDutyCycle(y),
                    thetaVelocity
                ),
                true
            );
        }
    }

    @Override
    public void end(boolean interrupted) {
        swerveSubsystem.drive(new ChassisVelocities(0.0, 0.0, 0.0), false);
    }
}
