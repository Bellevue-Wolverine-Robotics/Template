package frc.robot.subsystems;

import org.wpilib.epilogue.Logged;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.system.Notifier;
import org.wpilib.system.RobotController;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.telemetry.TelemetryLoggable;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.tunable.TunableBoolean;
import org.wpilib.tunable.Tunables;
import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;

import java.util.List;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.swerve.SwerveDrivetrain;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.SwerveRequest.ForwardPerspectiveValue;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;

import frc.robot.Robot;
import frc.robot.commands.AimPoseCommand;
import frc.robot.commands.AlignPoseCommand;
import frc.robot.constants.SwerveConstants;

import static org.wpilib.units.Units.*;

public class SwerveSubsystem extends SubsystemBase {
    private final SwerveDrivetrain<TalonFX, TalonFX, CANcoder> drivetrain = new SwerveDrivetrain<>(
        TalonFX::new, TalonFX::new, CANcoder::new,
        SwerveConstants.DRIVETRAIN_CONSTANTS,
        new SwerveModuleConstants[] {
            SwerveConstants.FRONT_LEFT_MODULE,
            SwerveConstants.FRONT_RIGHT_MODULE,
            SwerveConstants.BACK_LEFT_MODULE,
            SwerveConstants.BACK_RIGHT_MODULE
        }
    );

    private final SwerveRequest.FieldCentric fieldCentricRequest = new SwerveRequest.FieldCentric();
    private final SwerveRequest.ApplyFieldVelocity fieldVelocityRequest = new SwerveRequest.ApplyFieldVelocity();
    private final SwerveRequest.ApplyRobotVelocity robotVelocityRequest = new SwerveRequest.ApplyRobotVelocity();
    private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();

    @Logged(name = "Field")
    private final Field2d field = new Field2d();

    private final TunableBoolean useVision = Tunables.addBoolean("Use Vision", true);

    private final LEDSubsystem ledSubsystem;
    private final VisionSubsystem visionSubsystem;

    public SwerveSubsystem(LEDSubsystem ledSubsystem, VisionSubsystem visionSubsystem) {
        this.ledSubsystem = ledSubsystem;
        this.visionSubsystem = visionSubsystem;

        drivetrain.setStateStdDevs(SwerveConstants.STATE_STD_DEVS);

        try {
            RobotConfig config = RobotConfig.fromGUISettings();
            AutoBuilder.configure(
                this::getPosition,
                drivetrain::resetPose,
                this::getVelocity,
                (velocity, feedforward) -> drivetrain.setControl(
                    robotVelocityRequest.withVelocity(velocity.discretize(0.020))
                        .withWheelForceFeedforwardsX(feedforward.robotRelativeForcesXNewtons())
                        .withWheelForceFeedforwardsY(feedforward.robotRelativeForcesYNewtons())
                ),
                new PPHolonomicDriveController(
                    SwerveConstants.PATHPLANNER_TRANSLATIONAL_PID,
                    SwerveConstants.PATHPLANNER_ROTATIONAL_PID
                ),
                config,
                () -> MatchState.getAlliance().orElse(Alliance.BLUE) == Alliance.RED,
                this
            );
        } catch (Exception e) {
            DriverStationErrors.reportError("Failed to initialize PathPlanner", e.getStackTrace());
        }

        Telemetry.log("Field", field);

        if (Robot.isSimulation()) {
            @SuppressWarnings("resource")
            Notifier simNotifier = new Notifier(() -> {
                drivetrain.updateSimState(0.004, RobotController.getBatteryVoltage());
                visionSubsystem.updateSimulation(getPosition());
            });

            simNotifier.startPeriodic(0.004);
        }
    }

    @Logged(name = "Position")
    public Pose2d getPosition() {
        return drivetrain.getState().Pose;
    }

    @Logged(name = "Velocity")
    public ChassisVelocities getVelocity() {
        return drivetrain.getState().Velocity;
    }

    @Logged(name = "Measured States")
    public SwerveModuleVelocity[] getMeasuredStates() {
        return drivetrain.getState().ModuleVelocities;
    }

    @Logged(name = "Target States")
    public SwerveModuleVelocity[] getTargetStates() {
        return drivetrain.getState().ModuleTargets;
    }

    @Logged(name = "Widget")
    public TelemetryLoggable getWidget() {
        return new TelemetryLoggable() {
            @Override
            public String getTelemetryType() {
                return "SwerveDrive";
            }

            @Override
            public void logTo(TelemetryTable table) {
                table.log("Front Left Angle", drivetrain.getState().ModuleVelocities[0].angle.getRadians());
                table.log("Front Left Velocity", drivetrain.getState().ModuleVelocities[0].velocity);

                table.log("Front Right Angle", drivetrain.getState().ModuleVelocities[1].angle.getRadians());
                table.log("Front Right Velocity", drivetrain.getState().ModuleVelocities[1].velocity);

                table.log("Back Left Angle", drivetrain.getState().ModuleVelocities[2].angle.getRadians());
                table.log("Back Left Velocity", drivetrain.getState().ModuleVelocities[2].velocity);

                table.log("Back Right Angle", drivetrain.getState().ModuleVelocities[3].angle.getRadians());
                table.log("Back Right Velocity", drivetrain.getState().ModuleVelocities[3].velocity);

                table.log("Robot Angle", drivetrain.getState().Pose.getRotation().getRadians());
            }
        };
    }

    public double scaleTranslationalDutyCycle(DoubleSupplier input) {
        return input.getAsDouble() * SwerveConstants.MAXIMUM_TRANSLATIONAL_VELOCITY.in(MetersPerSecond);
    }

    public void driveRobotCentric(ChassisVelocities velocity) {
        drivetrain.setControl(robotVelocityRequest.withVelocity(velocity));
    }

    public void driveFieldCentric(ChassisVelocities velocity) {
        drivetrain.setControl(
            fieldVelocityRequest
                .withForwardPerspective(ForwardPerspectiveValue.OperatorPerspective)
                .withVelocity(velocity)
        );
    }

    public void brake() {
        drivetrain.setControl(brake);
    }

    public Command driveCommand(DoubleSupplier x, DoubleSupplier y, DoubleSupplier theta) {
        return run(() -> {
            drivetrain.setControl(
            fieldCentricRequest
                .withVelocityX(scaleTranslationalDutyCycle(x))
                .withVelocityY(scaleTranslationalDutyCycle(y))
                .withRotationalRate(theta.getAsDouble() * SwerveConstants.MAXIMUM_ANGULAR_VELOCITY.in(RadiansPerSecond))
            );}).withName("Field Centric Drive");
    }

    public Command aimCommand(Supplier<Pose2d> target, DoubleSupplier x, DoubleSupplier y) {
        return new AimPoseCommand(this, ledSubsystem, target, x, y).withName("Aim Position");
    }

    public Command alignCommand(Supplier<Pose2d> target) {
        return new AlignPoseCommand(this, ledSubsystem, target).withName("Align Position");
    }

    public Command zeroGyroCommand() {
        return runOnce(drivetrain::seedFieldCentric).withName("Zero Gyroscope");
    }

    @Override
    public void periodic() {
        MatchState.getAlliance().ifPresent(
            allianceColor -> drivetrain.setOperatorForwardDirection(
                allianceColor == Alliance.RED ? Rotation2d.fromDegrees(180.0) : Rotation2d.ZERO
            )
        );

        if (useVision.get()) {
            List<VisionSubsystem.PoseEstimate> estimates = visionSubsystem.getEstimates();

            for (VisionSubsystem.PoseEstimate estimate : estimates) {
                drivetrain.addVisionMeasurement(estimate.pose, estimate.timestamp, estimate.stdDevs);
            }
        }

        field.setRobotPose(getPosition());
    }
}
