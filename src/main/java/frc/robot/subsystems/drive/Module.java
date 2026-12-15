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

package frc.robot.subsystems.drive;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import frc.lib.EnergyLogger;
import frc.lib.network.LoggedTunablePIDF;
import org.littletonrobotics.junction.Logger;

import static frc.robot.subsystems.drive.DriveConstants.*;

public class Module {
    private static final EnergyLogger energyLogger = EnergyLogger.get();

    private final ModuleIO io;
    private final ModuleIOInputsAutoLogged inputs = new ModuleIOInputsAutoLogged();
    private final int index;

    private final Alert driveDisconnectedAlert;
    private final Alert turnDisconnectedAlert;

    public Module(ModuleIO io, int index) {
        this.io = io;
        this.index = index;

        driveDisconnectedAlert = new Alert("Disconnected drive motor on module " + index + ".", AlertType.kError);
        turnDisconnectedAlert = new Alert("Disconnected turn motor on module " + index + ".", AlertType.kError);
    }

    public void updateAndProcessInputs() {
        io.updateInputs(inputs);
        Logger.processInputs("Inputs/Drive/Module" + index, inputs);
    }

    public void periodicBeforeCommands() {
        energyLogger.reportPowerUsage(
                "Module/Drive/" + index,
                inputs.driveConnected ? inputs.driveAppliedVolts * inputs.driveCurrentAmps : 0.0
        );
        energyLogger.reportPowerUsage(
                "Module/Turn/" + index,
                inputs.turnConnected ? inputs.turnAppliedVolts * inputs.turnCurrentAmps : 0.0
        );

        // Update alerts
        driveDisconnectedAlert.set(!inputs.driveConnected);
        turnDisconnectedAlert.set(!inputs.turnConnected);
    }

    /** Last setpoint given to this module, logged every loop so it always shows up for PID tuning */
    private SwerveModuleState setpoint = new SwerveModuleState();
    /** NaN when the drive motor is running open loop (no velocity setpoint) */
    private double driveVelocitySetpointRadPerSec = 0.0;

    /** Call once per loop after the module has been commanded */
    public void logSetpoint() {
        String key = "Drive/Module" + index + "/";
        Logger.recordOutput(key + "DriveVelocitySetpointRadPerSec", driveVelocitySetpointRadPerSec);
        Logger.recordOutput(key + "DriveVelocityRadPerSec", inputs.driveVelocityRadPerSec);
        Logger.recordOutput(key + "TurnPositionSetpointRad", MathUtil.angleModulus(setpoint.angle.getRadians()));
        Logger.recordOutput(key + "TurnPositionRad", getTurnAngle().getRadians());
    }

    public SwerveModuleState getSetpoint() {
        return setpoint;
    }

    public void runSetpoint(SwerveModuleState state) {
        setpoint = state;
        driveVelocitySetpointRadPerSec = disableDriving ? Double.NaN : state.speedMetersPerSecond / driveConfig.wheelRadiusMeters();

        if (disableDriving) {
            io.setDriveOpenLoop(0.0);
        } else {
            io.setDriveClosedLoop(state.speedMetersPerSecond / driveConfig.wheelRadiusMeters());
        }

        // Anti-jitter
        if (Math.abs(state.speedMetersPerSecond) < 1e-4 && Math.abs(getTurnAngle().minus(state.angle).getRadians()) < 0.1) {
            io.setTurnOpenLoop(0.0);
        } else {
            io.setTurnClosedLoop(state.angle.getRadians());
        }
    }

    public boolean isAnythingDisconnected() {
        return !inputs.driveConnected || !inputs.turnConnected;
    }

    /**
     * Runs the module with the specified output while controlling to zero degrees.
     */
    public void runCharacterization(double output) {
        setpoint = new SwerveModuleState(0.0, Rotation2d.kZero);
        driveVelocitySetpointRadPerSec = Double.NaN;

        io.setDriveOpenLoop(output);
        io.setTurnClosedLoop(0.0);
    }

    /**
     * Disables all outputs to motors.
     */
    public void stop() {
        // Turn is coasting, so show the setpoint as wherever the module currently is
        setpoint = new SwerveModuleState(0.0, getTurnAngle());
        driveVelocitySetpointRadPerSec = 0.0;

        io.setDriveOpenLoop(0.0);
        io.setTurnOpenLoop(0.0);
    }

    public void setDrivePIDF(LoggedTunablePIDF newGains) {
        io.setDrivePIDF(newGains);
    }

    public void setTurnPIDF(LoggedTunablePIDF newGains) {
        io.setTurnPIDF(newGains);
    }

    public void setBrakeMode(boolean enable) {
        io.setDriveBrakeMode(enable);
        io.setTurnBrakeMode(enable);
    }

    /**
     * Returns the current turn angle of the module.
     */
    public Rotation2d getTurnAngle() {
        return new Rotation2d(MathUtil.angleModulus(inputs.turnPositionRad));
    }

    public double getDrivePositionRad() {
        return inputs.drivePositionRad;
    }

    public double getDriveVelocityRadPerSec() {
        return inputs.driveVelocityRadPerSec;
    }

    /**
     * Returns the current drive position of the module in meters.
     */
    public double getDrivePositionMeters() {
        return inputs.drivePositionRad * driveConfig.wheelRadiusMeters();
    }

    /**
     * Returns the current drive velocity of the module in meters per second.
     */
    public double getDriveVelocityMetersPerSec() {
        return inputs.driveVelocityRadPerSec * driveConfig.wheelRadiusMeters();
    }

    public double getDriveCurrentAmps() {
        return inputs.driveCurrentAmps;
    }

    /**
     * Returns the module position (turn angle and drive position).
     */
    public SwerveModulePosition getPosition() {
        return new SwerveModulePosition(getDrivePositionMeters(), getTurnAngle());
    }

    /**
     * Returns the module state (turn angle and drive velocity).
     */
    public SwerveModuleState getState() {
        return new SwerveModuleState(getDriveVelocityMetersPerSec(), getTurnAngle());
    }

    /**
     * Returns the timestamps of the samples received this cycle.
     */
    public double[] getOdometryTimestamps() {
        return inputs.odometryTimestamps;
    }

    public double[] getOdometryDrivePositionsRad() {
        return inputs.odometryDrivePositionsRad;
    }

    public double[] getOdometryTurnPositionsRad() {
        return inputs.odometryTurnPositionsRad;
    }
}
