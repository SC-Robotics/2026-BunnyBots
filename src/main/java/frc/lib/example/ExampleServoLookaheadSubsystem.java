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
 * Hobby servo on a roboRIO PWM port, commanded a profile shifted into the future.
 * The servo lags behind what it's told, so sending it where the profile will be in
 * profileLookaheadTimeSec makes it track the real profile better. Tune the lookahead on the robot
 * (watch the servo, it has no feedback to graph).
 */
public class ExampleServoLookaheadSubsystem implements Periodic {
    private static final double minPositionRad = Units.degreesToRadians(0);
    private static final double maxPositionRad = Units.degreesToRadians(180);
    private static final double initialPositionRad = minPositionRad;

    private static final TrapezoidProfile.Constraints constraints = new TrapezoidProfile.Constraints(2, 8);

    private static final double positionToleranceRad = Units.degreesToRadians(5);

    private static final LoggedTunableNumber profileLookaheadTimeSec = new LoggedTunableNumber("ExampleServoLookaheadSubsystem/ProfileLookaheadTimeSec", 0.1);
    private static final LoggedTunableNumber middleSetpointDegrees = new LoggedTunableNumber("ExampleServoLookaheadSubsystem/Goal/MiddleDegrees", 90);

    private final Motor servo = Motor.createServo(
            "ExampleServoLookaheadSubsystem",
            // TODO change me: PWM port 1, 180 deg servo, ~8.7 rad/s (0.12 s/60 deg)
            new MotorIOServo.Config(1, 8.7),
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
    private Double lastSetpointRad = null;
    // goalState is just for logging the profile we want to follow.
    // lookaheadState is shifted some seconds into the future, and is what the servo is told.
    private TrapezoidProfile.State goalState = new TrapezoidProfile.State(initialPositionRad, 0.0);
    private TrapezoidProfile.State lookaheadState = new TrapezoidProfile.State(initialPositionRad, 0.0);

    private static ExampleServoLookaheadSubsystem instance;

    public static synchronized ExampleServoLookaheadSubsystem get() {
        if (instance == null) {
            instance = new ExampleServoLookaheadSubsystem();
        }

        return instance;
    }

    private ExampleServoLookaheadSubsystem() {
        if (instance != null) {
            Util.error("Duplicate ExampleServoLookaheadSubsystem created");
        }
    }

    @Override
    public void periodicAfterCommands() {
        Logger.recordOutput("ExampleServoLookaheadSubsystem/Goal", goal);
        if (DriverStation.isDisabled() || servo.isEmergencyStopped()) {
            // Stops PWM pulses
            servo.setVoltageRequest(0.0);

            lastSetpointRad = null;
            // Reset states to (estimated) current position
            goalState = new TrapezoidProfile.State(servo.getPositionRad(), 0.0);
            lookaheadState = goalState;
        } else {
            double setpointRad = MathUtil.clamp(goal.setpointRad.getAsDouble(), minPositionRad, maxPositionRad);
            Logger.recordOutput("ExampleServoLookaheadSubsystem/OriginalSetpointRad", setpointRad);
            TrapezoidProfile.State wantedState = new TrapezoidProfile.State(setpointRad, 0.0);

            if (lastSetpointRad == null || setpointRad != lastSetpointRad) {
                // Setpoint changed - shift setpoint profile into the future
                lookaheadState = profile.calculate(profileLookaheadTimeSec.get(), lookaheadState, wantedState);
            }
            lastSetpointRad = setpointRad;

            goalState = profile.calculate(Constants.loopPeriod, goalState, wantedState);
            lookaheadState = profile.calculate(Constants.loopPeriod, lookaheadState, wantedState);

            servo.setPositionRequest(lookaheadState.position);
        }

        // Logged every loop (even disabled). PositionRad is an estimate, a servo has no feedback
        Logger.recordOutput("ExampleServoLookaheadSubsystem/ProfileSetpointRad", goalState.position);
        Logger.recordOutput("ExampleServoLookaheadSubsystem/LookaheadSetpointRad", lookaheadState.position);
        Logger.recordOutput("ExampleServoLookaheadSubsystem/EstimatedPositionRad", servo.getPositionRad());
    }

    @AutoLogOutput(key = "ExampleServoLookaheadSubsystem/AtGoal")
    public boolean atGoal() {
        return Math.abs(servo.getPositionRad() - goal.setpointRad.getAsDouble()) <= positionToleranceRad;
    }

    public Command waitUntilAtGoal() {
        return Commands.waitUntil(this::atGoal);
    }
}
