package frc.robot.subsystems.elevator;

import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.lib.Util;
import frc.lib.devices.motor.CtrlSparkMaxConfig;
import frc.lib.devices.motor.MechanismSim;
import frc.lib.devices.motor.Motor;
import frc.lib.network.LoggedTunableNumber;
import frc.lib.network.LoggedTunablePIDF;
import frc.lib.subsystem.Periodic;
import frc.robot.BuildConstants;
import frc.robot.Constants;
import frc.robot.OperatorDashboard;
import lombok.Getter;
import lombok.RequiredArgsConstructor;
import lombok.Setter;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

import java.util.function.DoubleSupplier;

/**
 * Rope-and-pulley elevator that lifts the arm pivot. NEO 550 on a Spark Max, 16:1 to the rope spool.
 * Heights are in meters; the motor works in spool radians (height = spool rad * spool radius).
 */
public class Elevator implements Periodic {
    // TODO set to the real CAN ID (drive uses 4, 11-18, arm pivot 20)
    private static final int canID = 21;
    private static final double gearRatio = 16.0;
    // TODO measure the spool the rope wraps on (diameter including one layer of rope)
    private static final double spoolRadiusMeters = Units.inchesToMeters(1.0) / 2.0;

    // TODO set real travel. 0 = bottom
    private static final double minHeightMeters = 0.0;
    private static final double maxHeightMeters = 0.5;
    // The encoder is seeded with this at boot, so the elevator must be at the bottom when the robot turns on
    private static final double initialHeightMeters = minHeightMeters;

    private static final TrapezoidProfile.Constraints constraints = new TrapezoidProfile.Constraints(1.0, 3.0);

    private static final double heightToleranceMeters = Units.inchesToMeters(1.0);

    private static final LoggedTunableNumber profileLookaheadTimeSec = new LoggedTunableNumber("Elevator/ProfileLookaheadTimeSec", 0.15);
    private static final LoggedTunableNumber middleHeightMeters = new LoggedTunableNumber("Elevator/Goal/MiddleMeters", 0.25);

    private static final OperatorDashboard operatorDashboard = OperatorDashboard.get();

    private final Motor motor = Motor
            .createSparkMax(
                    "Elevator",
                    canID,
                    new CtrlSparkMaxConfig()
                            .withNeutralMode(NeutralModeValue.Brake)
                            .withInverted(false)
                            .withGearRatio(gearRatio)
                            // NEO 550s burn out quickly when stalled, keep this low
                            .withCurrentLimit(30),
                    heightToSpoolRad(initialHeightMeters),
                    MechanismSim.elevator(
                            3.0, // TODO carriage + arm pivot + grabber mass in kg (sim only)
                            spoolRadiusMeters,
                            minHeightMeters,
                            maxHeightMeters,
                            true
                    )
            )
            .withPositionGains(switch (BuildConstants.mode) {
                // Gains are per spool radian. kG holds the arm up against gravity
                case REAL, REPLAY -> new LoggedTunablePIDF("Elevator/Gains")
                        .withP(0.5)
                        .withG(0.0, GravityTypeValue.Elevator_Static);
                case SIM -> new LoggedTunablePIDF("Elevator/Gains")
                        .withP(2.0)
                        .withG(0.0, GravityTypeValue.Elevator_Static);
            });

    @RequiredArgsConstructor
    public enum Goal {
        BOTTOM(() -> minHeightMeters),
        MIDDLE(middleHeightMeters::get),
        TOP(() -> maxHeightMeters),
        ;

        /** Should be constant for every loop cycle */
        private final DoubleSupplier heightMeters;
    }

    @Setter
    @Getter
    private Goal goal = Goal.BOTTOM;

    private final TrapezoidProfile profile = new TrapezoidProfile(constraints);
    private Double lastSetpointMeters = null;
    // goalState is just for logging the profile we want to follow.
    // lookaheadState is shifted some seconds into the future, and is used for PID setpoint.
    private TrapezoidProfile.State goalState = new TrapezoidProfile.State(initialHeightMeters, 0.0);
    private TrapezoidProfile.State lookaheadState = new TrapezoidProfile.State(initialHeightMeters, 0.0);

    private static Elevator instance;

    public static synchronized Elevator get() {
        if (instance == null) {
            instance = new Elevator();
        }

        return instance;
    }

    private Elevator() {
        if (instance != null) {
            Util.error("Duplicate Elevator created");
        }
    }

    private static double heightToSpoolRad(double heightMeters) {
        return heightMeters / spoolRadiusMeters;
    }

    public double getHeightMeters() {
        return motor.getPositionRad() * spoolRadiusMeters;
    }

    @Override
    public void periodicBeforeCommands() {
        // Apply network inputs
        if (!motor.isEmergencyStopped() && operatorDashboard.coastOverride.hasChanged()) {
            motor.setNeutralMode(operatorDashboard.coastOverride.get() ? NeutralModeValue.Coast : NeutralModeValue.Brake);
        }
    }

    @Override
    public void periodicAfterCommands() {
        Logger.recordOutput("Elevator/Goal", goal);
        if (DriverStation.isDisabled() || motor.isEmergencyStopped()) {
            motor.setVoltageRequest(0.0);

            lastSetpointMeters = null;
            // Reset states to current position
            goalState = new TrapezoidProfile.State(getHeightMeters(), 0.0);
            lookaheadState = goalState;
        } else {
            double setpointMeters = MathUtil.clamp(goal.heightMeters.getAsDouble(), minHeightMeters, maxHeightMeters);
            Logger.recordOutput("Elevator/OriginalSetpointMeters", setpointMeters);
            TrapezoidProfile.State wantedState = new TrapezoidProfile.State(setpointMeters, 0.0);

            if (lastSetpointMeters == null || setpointMeters != lastSetpointMeters) {
                // Setpoint changed - shift setpoint profile into the future
                lookaheadState = profile.calculate(profileLookaheadTimeSec.get(), lookaheadState, wantedState);
            }
            lastSetpointMeters = setpointMeters;

            goalState = profile.calculate(Constants.loopPeriod, goalState, wantedState);
            lookaheadState = profile.calculate(Constants.loopPeriod, lookaheadState, wantedState);

            motor.setPositionRequest(heightToSpoolRad(lookaheadState.position));
        }

        // Logged every loop (even disabled) so setpoint vs measured can be graphed for tuning
        Logger.recordOutput("Elevator/ProfileSetpointMeters", goalState.position);
        Logger.recordOutput("Elevator/LookaheadSetpointMeters", lookaheadState.position);
        Logger.recordOutput("Elevator/HeightMeters", getHeightMeters());
    }

    @AutoLogOutput(key = "Elevator/AtGoal")
    public boolean atGoal() {
        return Math.abs(getHeightMeters() - goal.heightMeters.getAsDouble()) <= heightToleranceMeters;
    }

    public Command toggleBottomTop() {
        return Commands.runOnce(() -> goal = goal == Goal.TOP ? Goal.BOTTOM : Goal.TOP);
    }

    public Command waitUntilAtGoal() {
        return Commands.waitUntil(this::atGoal);
    }
}
