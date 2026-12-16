package frc.lib.example;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.lib.Util;
import frc.lib.devices.motor.Motor;
import frc.lib.devices.motor.MotorIOServo;
import frc.lib.network.LoggedTunableNumber;
import frc.lib.subsystem.Periodic;
import frc.robot.Constants;
import lombok.Getter;
import lombok.RequiredArgsConstructor;
import lombok.Setter;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

import java.util.function.DoubleSupplier;

/**
 * Hobby servo on a roboRIO PWM port, moved along a trapezoid profile.
 * Without a profile a servo slams to the new angle at full speed; the profile makes it move smoothly.
 * No gains: the servo closes its own loop, we just feed it the profile position every loop.
 */
public class ExampleServoProfiledSubsystem implements Periodic {
    private static final double minPositionRad = Units.degreesToRadians(0);
    private static final double maxPositionRad = Units.degreesToRadians(180);
    private static final double initialPositionRad = minPositionRad;

    // Keep max velocity below the servo's real speed or it can't keep up with the profile
    private static final TrapezoidProfile.Constraints constraints = new TrapezoidProfile.Constraints(2, 8);

    private static final double positionToleranceRad = Units.degreesToRadians(5);

    private static final LoggedTunableNumber middleSetpointDegrees = new LoggedTunableNumber("ExampleServoProfiledSubsystem/Goal/MiddleDegrees", 90);

    private final Motor servo = Motor.createServo(
            "ExampleServoProfiledSubsystem",
            // TODO change me: PWM port 0, 180 deg servo, ~8.7 rad/s (0.12 s/60 deg)
            new MotorIOServo.Config(0, 8.7),
            initialPositionRad
    );

    @RequiredArgsConstructor
    public enum Goal {
        STOW(() -> minPositionRad),
        DEPLOY(() -> maxPositionRad),
        MIDDLE(() -> Units.degreesToRadians(middleSetpointDegrees.get())),
        ;

        /** Should be constant for every loop cycle */
        private final DoubleSupplier setpointRad;
    }

    @Setter
    @Getter
    private Goal goal = Goal.STOW;

    private final TrapezoidProfile profile = new TrapezoidProfile(constraints);
    private TrapezoidProfile.State state = new TrapezoidProfile.State(initialPositionRad, 0.0);

    private static ExampleServoProfiledSubsystem instance;

    public static synchronized ExampleServoProfiledSubsystem get() {
        if (instance == null) {
            instance = new ExampleServoProfiledSubsystem();
        }

        return instance;
    }

    private ExampleServoProfiledSubsystem() {
        if (instance != null) {
            Util.error("Duplicate ExampleServoProfiledSubsystem created");
        }
    }

    @Override
    public void periodicAfterCommands() {
        Logger.recordOutput("ExampleServoProfiledSubsystem/Goal", goal);
        if (DriverStation.isDisabled() || servo.isEmergencyStopped()) {
            // Stops PWM pulses
            servo.setVoltageRequest(0.0);

            // Reset state to (estimated) current position
            state = new TrapezoidProfile.State(servo.getPositionRad(), 0.0);
        } else {
            double setpointRad = MathUtil.clamp(goal.setpointRad.getAsDouble(), minPositionRad, maxPositionRad);
            Logger.recordOutput("ExampleServoProfiledSubsystem/OriginalSetpointRad", setpointRad);

            state = profile.calculate(Constants.loopPeriod, state, new TrapezoidProfile.State(setpointRad, 0.0));
            servo.setPositionRequest(state.position);
        }

        // Logged every loop (even disabled). PositionRad is an estimate, a servo has no feedback
        Logger.recordOutput("ExampleServoProfiledSubsystem/ProfileSetpointRad", state.position);
        Logger.recordOutput("ExampleServoProfiledSubsystem/EstimatedPositionRad", servo.getPositionRad());
    }

    @AutoLogOutput(key = "ExampleServoProfiledSubsystem/AtGoal")
    public boolean atGoal() {
        return Math.abs(servo.getPositionRad() - goal.setpointRad.getAsDouble()) <= positionToleranceRad;
    }

    public Command waitUntilAtGoal() {
        return Commands.waitUntil(this::atGoal);
    }
}
