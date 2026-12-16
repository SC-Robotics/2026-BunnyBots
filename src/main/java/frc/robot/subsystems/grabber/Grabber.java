package frc.robot.subsystems.grabber;

import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.lib.Util;
import frc.lib.devices.motor.Motor;
import frc.lib.devices.motor.MotorIOServo;
import frc.lib.network.LoggedTunableNumber;
import frc.lib.subsystem.Periodic;
import lombok.Getter;
import lombok.RequiredArgsConstructor;
import lombok.Setter;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

import java.util.function.DoubleSupplier;

/** Grabber on the end of the arm pivot: hobby servo on roboRIO PWM port 0, swings between open and closed. */
public class Grabber implements Periodic {
    private static final int pwmPort = 0;
    // Only used for the position estimate. Typical hobby servo: 0.12 s/60 deg ~= 8.7 rad/s
    private static final double servoSpeedRadPerSec = 8.7;

    private static final double positionToleranceRad = Units.degreesToRadians(5);

    // Tune these on the robot (0-180 deg servo travel)
    private static final LoggedTunableNumber openDegrees = new LoggedTunableNumber("Grabber/Goal/OpenDegrees", 0);
    private static final LoggedTunableNumber closedDegrees = new LoggedTunableNumber("Grabber/Goal/ClosedDegrees", 90);

    private final Motor servo = Motor.createServo(
            "Grabber",
            new MotorIOServo.Config(pwmPort, servoSpeedRadPerSec),
            Units.degreesToRadians(openDegrees.get())
    );

    @RequiredArgsConstructor
    public enum Goal {
        OPEN(() -> Units.degreesToRadians(openDegrees.get())),
        CLOSED(() -> Units.degreesToRadians(closedDegrees.get())),
        ;

        private final DoubleSupplier setpointRad;
    }

    @Setter
    @Getter
    private Goal goal = Goal.OPEN;

    private static Grabber instance;

    public static synchronized Grabber get() {
        if (instance == null) {
            instance = new Grabber();
        }

        return instance;
    }

    private Grabber() {
        if (instance != null) {
            Util.error("Duplicate Grabber created");
        }
    }

    @Override
    public void periodicAfterCommands() {
        Logger.recordOutput("Grabber/Goal", goal);
        double setpointRad = goal.setpointRad.getAsDouble();
        if (DriverStation.isDisabled() || servo.isEmergencyStopped()) {
            // Stops PWM pulses
            servo.setVoltageRequest(0.0);
        } else {
            servo.setPositionRequest(setpointRad);
        }

        Logger.recordOutput("Grabber/SetpointRad", setpointRad);
        // Estimate only, the servo has no feedback
        Logger.recordOutput("Grabber/EstimatedPositionRad", servo.getPositionRad());
    }

    @AutoLogOutput(key = "Grabber/AtGoal")
    public boolean atGoal() {
        return Math.abs(servo.getPositionRad() - goal.setpointRad.getAsDouble()) <= positionToleranceRad;
    }

    public Command toggle() {
        return Commands.runOnce(() -> goal = goal == Goal.OPEN ? Goal.CLOSED : Goal.OPEN);
    }

    public Command waitUntilAtGoal() {
        return Commands.waitUntil(this::atGoal);
    }
}
