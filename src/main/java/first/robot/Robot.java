// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import com.ctre.phoenix6.HootAutoReplay;
// import com.ctre.phoenix6.HootReplay;  // only needed for log replay (see below)

import org.wpilib.framework.TimedRobot;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.driverstation.RobotState;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.simulation.DriverStationSim; 

import first.robot.util.DataLogging;

public class Robot extends TimedRobot {
    /*
     * Hoot log replay (CTRE example). Only enable this when you actually want to replay a log.
     * It must be constructed BEFORE any Phoenix devices are created (field initializers run
     * before the constructor body, so this placement is early enough).
     * Point it at a real .hoot file; the CTRE example path is just a placeholder.
     */
    // @SuppressWarnings("unused")
    // private final HootReplay m_replay = new HootReplay("./logs/example.hoot");

    private Command m_autonomousCommand;

    private final RobotContainer m_robotContainer;

    /* log and replay timestamp and Driver Station data */
    private final HootAutoReplay m_timeAndDSReplay = new HootAutoReplay()
        .withTimestampReplay()
        .withDriverStationReplay()
        .withJoystickReplay();

    public static final boolean TUNING = true;   // false for competition

    public Robot() {
        DataLogging.start();

        m_robotContainer = new RobotContainer();

        // Runs the replay update slightly before the main loop each cycle (was a call at the
        // top of robotPeriodic() before)
        addPeriodic(m_timeAndDSReplay::update, DEFAULT_PERIOD, -0.001);
    }

    @Override
    public void robotPeriodic() {
        CommandScheduler.getInstance().run();
        m_robotContainer.updateLogging();

        if (TUNING && !RobotState.isFMSAttached()) {
            m_robotContainer.updateTuning();
        }
    }

    @Override
    public void disabledInit() {}

    @Override
    public void disabledPeriodic() {
        // Apply edited current limits now, while the robot is safely disabled
        m_robotContainer.updateWhileDisabled();
    }

    @Override
    public void disabledExit() {}

    @Override
    public void autonomousInit() {
        m_autonomousCommand = m_robotContainer.getAutonomousCommand();

        if (m_autonomousCommand != null) {
            CommandScheduler.getInstance().schedule(m_autonomousCommand);
        }
    }

    @Override
    public void autonomousPeriodic() {}

    @Override
    public void autonomousExit() {}

    @Override
    public void teleopInit() {
        if (m_autonomousCommand != null) {
            CommandScheduler.getInstance().cancel(m_autonomousCommand);
        }
    }

    @Override
    public void teleopPeriodic() {}

    @Override
    public void teleopExit() {}

    @Override
    public void utilityInit() {
        CommandScheduler.getInstance().cancelAll();
    }

    @Override
    public void utilityPeriodic() {}

    @Override
    public void utilityExit() {}

    @Override
    public void simulationInit() {
        DriverStationSim.setAllianceStationId(AllianceStationID.BLUE_1); // Forces the simulation GUI to initialize with the specified Alliance Station
        DriverStationSim.notifyNewData();
    }

    @Override
    public void simulationPeriodic() {}
}