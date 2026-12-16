// Copyright 2021-2025 FRC 6328
// http://github.com/Mechanical-Advantage
//
// This program is free software; you can redistribute it and/or
// modify it under the terms of the GNU General Public License
// version 3 as published by the Free Software Foundation or
// available in the root directory of this project.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
// GNU General Public License for more details.

package frc.robot;

import com.ctre.phoenix6.SignalLogger;
import com.revrobotics.util.StatusLogger;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.lib.LoggedTracer;
import frc.lib.subsystem.Periodic;
import org.littletonrobotics.junction.AutoLogOutputManager;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.littletonrobotics.urcl.URCL;

import java.lang.reflect.Array;
import java.util.List;

/**
 * The VM is configured to automatically run this class, and to call the functions corresponding to
 * each mode, as described in the TimedRobot documentation. If you change the name of this class or
 * the package after creating this project, you must also update the build.gradle file in the
 * project.
 */
public class Robot extends LoggedRobot {
    private final RobotContainer robotContainer;
    private Command autonomousCommand;
    private Command testCommand;

    private final List<Periodic> periodics;

    public Robot() {
        super(Constants.loopPeriod);

        // Stop REV and CTRE loggers
        StatusLogger.disableAutoLogging();
        SignalLogger.enableAutoLogging(false);

        AutoLogOutputManager.addPackage("frc");

        Logger.recordMetadata("* ProjectName", BuildInfo.MAVEN_NAME);
        Logger.recordMetadata("* BuildDate", BuildInfo.BUILD_DATE);
        Logger.recordMetadata("* GitSHA", BuildInfo.GIT_SHA);
        Logger.recordMetadata("* GitDate", BuildInfo.GIT_DATE);
        Logger.recordMetadata("* GitBranch", BuildInfo.GIT_BRANCH);
        switch (BuildInfo.DIRTY) {
            case 0:
                Logger.recordMetadata("* GitDirty", "All changes committed");
                break;
            case 1:
                Logger.recordMetadata("* GitDirty", "Uncommitted changes");
                break;
            default:
                Logger.recordMetadata("* GitDirty", "Unknown");
                break;
        }
        logConstantClass(Constants.class, null);
        logConstantClass(BuildConstants.class, null);

        switch (BuildConstants.mode) {
            case REAL -> {
                Logger.addDataReceiver(new WPILOGWriter()); // Log to a USB stick ("/U/logs")
                Logger.addDataReceiver(new NT4Publisher()); // Log to NetworkTables
            }
            case SIM -> Logger.addDataReceiver(new NT4Publisher());
            case REPLAY -> {
                String logPath = LogFileUtil.findReplayLog(); // Pull the replay log from AdvantageScope (or prompt the user)
                Logger.setReplaySource(new WPILOGReader(logPath)); // Read replay log
                Logger.addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim"))); // Save outputs to a new log
                if (Constants.Simulation.replayRunAsFastAsPossible) {
                    setUseTiming(false); // Run as fast as possible
                } else {
                    setUseTiming(true); // Run at normal speed
                    Logger.addDataReceiver(new NT4Publisher()); // Log to NetworkTables if we are replaying in real time
                }
            }
        }

        // Log Spark data
        Logger.registerURCL(URCL.startExternal());

        // Start AdvantageKit logger
        Logger.start();

        // Configure brownout voltage
        RobotController.setBrownoutVoltage(6.0);

        // Disable controller disconnection alerts since we have our own alert
        DriverStation.silenceJoystickConnectionWarning(true);

        // No references to RobotContainer/RobotState/any subsystem should be made before this point!
        System.out.println("********** Initializing RobotContainer **********");
        robotContainer = new RobotContainer();

        periodics = List.of(
                // Order matters! Execution order is ascending (that is, the first one listed will execute first)
                // Update all devices (motor inputs are logged here)
                robotContainer.deviceManager,
                // Drive depends on controller
                robotContainer.controller,
                robotContainer.drive,
                // Pose stuff - after drive, but before anything else that might use pose
                robotContainer.robotState,
                robotContainer.operatorDashboard,
                robotContainer.elevator,
                robotContainer.armPivot,
                robotContainer.grabber,

                // Misc
                robotContainer.canLogger,
                robotContainer.energyLogger
        );
    }

    private void logConstantClass(Class<?> clazz, String parentName) {
        var parent = (parentName != null ? parentName + "." : "");
        for (var field : clazz.getFields()) {
            var key = parent + clazz.getSimpleName() + "." + field.getName();
            try {
                var value = field.get(null);

                if (value.getClass().isArray()) {
                    for (int i = 0; i < Array.getLength(value); i++) {
                        Logger.recordMetadata(key + "[" + i + "]", Array.get(value, i).toString());
                    }
                } else {
                    Logger.recordMetadata(key, value.toString());
                }
            } catch (Throwable e) {
                Logger.recordMetadata(key, "Unknown");
            }
        }
        for (var subclass : clazz.getClasses()) {
            if (subclass.isEnum())
                continue;

            logConstantClass(subclass, parent + clazz.getSimpleName());
        }
    }

    @Override
    public void robotPeriodic() {
        LoggedTracer.reset();

        if (BuildConstants.isSim) {
            SimManager.get().periodicBeforeNormalCode();
            LoggedTracer.record("Simulation");
        }

        for (var periodic : periodics) {
            periodic.updateAndProcessInputs();
            LoggedTracer.record(periodic.getClass().getSimpleName() + "updateAndProcessInputs");
        }

        for (var periodic : periodics) {
            periodic.periodicBeforeCommands();
            LoggedTracer.record(periodic.getClass().getSimpleName() + "PeriodicBeforeCommands");
        }

        // Run the command scheduler.
        // CommandBasedSubsystem periodics are run by this loop, not the scheduler
        CommandScheduler.getInstance().run();
        LoggedTracer.record("CommandScheduler");

        for (var periodic : periodics) {
            periodic.periodicAfterCommands();
            LoggedTracer.record(periodic.getClass().getSimpleName() + "PeriodicAfterCommands");
        }
    }

    @Override
    public void autonomousInit() {
        autonomousCommand = robotContainer.getAutonomousCommand();

        if (autonomousCommand != null) {
            CommandScheduler.getInstance().schedule(autonomousCommand);
        }
    }

    @Override
    public void autonomousExit() {
        // We want this to run before the command scheduler, so it goes in autonomousExit
        if (autonomousCommand != null) {
            autonomousCommand.cancel();
            autonomousCommand = null;
        }
    }

    @Override
    public void testInit() {
        // Cancels all running commands at the start of test mode.
        CommandScheduler.getInstance().cancelAll();

        testCommand = robotContainer.getTestCommand();
        CommandScheduler.getInstance().schedule(testCommand);
    }

    @Override
    public void testExit() {
        // We want this to run before the command scheduler, so it goes in testExit
        if (testCommand != null) {
            testCommand.cancel();
            testCommand = null;
        }
    }
}
