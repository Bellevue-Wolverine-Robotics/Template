// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import org.wpilib.epilogue.Epilogue;
import org.wpilib.epilogue.Logged;
import org.wpilib.net.WebServer;
import org.wpilib.system.DataLogManager;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.system.Filesystem;
import org.wpilib.framework.TimedRobot;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;

public class Robot extends TimedRobot {
    private Command autonomousCommand;

    @Logged(name = "Robot Container")
    private final RobotContainer robotContainer;

    @Logged(name = "Scheduler")
    private final CommandScheduler commandScheduler;

    public Robot() {
        robotContainer = new RobotContainer();
        commandScheduler = CommandScheduler.getInstance();

        Epilogue.bind(this);
        WebServer.start(5800, Filesystem.getDeployDirectory().getPath());
        DataLogManager.start();
        DriverStation.startDataLog(DataLogManager.getLog());
    }

    @Override
    public void robotPeriodic() {
        commandScheduler.run();
    }

    @Override
    public void disabledStart() {}

    @Override
    public void disabledPeriodic() {}

    @Override
    public void disabledEnd() {}

    @Override
    public void autonomousStart() {
       autonomousCommand = robotContainer.getAutonomousCommand();

        if (autonomousCommand != null) {
            commandScheduler.schedule(autonomousCommand);
        }
    }

    @Override
    public void autonomousPeriodic() {}

    @Override
    public void autonomousEnd() {}

    @Override
    public void teleopStart() {
        if (autonomousCommand != null) {
            autonomousCommand.cancel();
        }
    }

    @Override
    public void teleopPeriodic() {}

    @Override
    public void teleopEnd() {}

    @Override
    public void utilityStart() {
        commandScheduler.cancelAll();
    }

    @Override
    public void utilityPeriodic() {}

    @Override
    public void utilityEnd() {}
}
