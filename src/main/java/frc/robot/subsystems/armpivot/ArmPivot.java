package frc.robot.subsystems.armpivot;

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

/** Arm pivot: NEO 1.1 on a Spark Max, 125:1, lookahead-profiled position control. */
public class ArmPivot implements Periodic {
    // TODO set to the real CAN ID (drive uses 4, 11-18)
    private static final int canID = 18;
    private static final double gearRatio = 125.0;
    // Through Bore on the Spark Max data port, 1:1 with the pivot.
    // TODO calibrate: set to 0, deploy, put the arm level with the ground, then copy Inputs/ArmPivot/PositionRad here
    private static final double absoluteEncoderOffsetRad = 0.0;
    // TODO flip if PositionRad goes down when the arm goes up
    private static final boolean absoluteEncoderInverted = false;

    // 0 = parallel with ground. TODO set real limits
    private static final double minPositionRad = Units.degreesToRadians(0);
    private static final double maxPositionRad = Units.degreesToRadians(90);
    // Only used to start the sim, the absolute encoder gives the real position at boot
    private static final double initialPositionRad = maxPositionRad;

    private static final TrapezoidProfile.Constraints constraints = new TrapezoidProfile.Constraints(1, 3);

    private static final double positionToleranceRad = Units.degreesToRadians(10);

    private static final LoggedTunableNumber profileLookaheadTimeSec = new LoggedTunableNumber("ArmPivot/ProfileLookaheadTimeSec", 0.15);
    private static final LoggedTunableNumber agitateSetpointDegrees = new LoggedTunableNumber("ArmPivot/Goal/AgitateDegrees", 45);

    private static final OperatorDashboard operatorDashboard = OperatorDashboard.get();

    private final Motor motor = Motor
            .createSparkMax(
                    "ArmPivot",
                    canID,
                    new CtrlSparkMaxConfig()
                            .withNeutralMode(NeutralModeValue.Brake)
                            .withInverted(false)
                            .withGearRatio(gearRatio)
                            .withAbsoluteEncoder(absoluteEncoderInverted, absoluteEncoderOffsetRad)
                            .withCurrentLimit(40),
                    initialPositionRad,
                    MechanismSim.arm(
                            0.1,
                            Units.inchesToMeters(10),
                            minPositionRad,
                            maxPositionRad,
                            true
                    )
            )
            .withPositionGains(switch (BuildConstants.mode) {
                case REAL, REPLAY -> new LoggedTunablePIDF("ArmPivot/Gains")
                        .withP(1.0);
                case SIM -> new LoggedTunablePIDF("ArmPivot/Gains")
                        .withP(10.0);
            });

    @RequiredArgsConstructor
    public enum Goal {
        STOW(() -> maxPositionRad),
        DEPLOY(() -> minPositionRad),
        AGITATE(() -> Units.degreesToRadians(agitateSetpointDegrees.get())),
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
    // lookaheadState is shifted some seconds into the future, and is used for PID setpoint.
    private TrapezoidProfile.State goalState = new TrapezoidProfile.State(initialPositionRad, 0.0);
    private TrapezoidProfile.State lookaheadState = new TrapezoidProfile.State(initialPositionRad, 0.0);

    private static ArmPivot instance;

    public static synchronized ArmPivot get() {
        if (instance == null) {
            instance = new ArmPivot();
        }

        return instance;
    }

    private ArmPivot() {
        if (instance != null) {
            Util.error("Duplicate ArmPivot created");
        }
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
        Logger.recordOutput("ArmPivot/Goal", goal);
        if (DriverStation.isDisabled() || motor.isEmergencyStopped()) {
            motor.setVoltageRequest(0.0);

            lastSetpointRad = null;
            // Reset states to current position
            goalState = new TrapezoidProfile.State(motor.getPositionRad(), 0.0);
            lookaheadState = goalState;
        } else {
            double setpointRad = MathUtil.clamp(goal.setpointRad.getAsDouble(), minPositionRad, maxPositionRad);
            Logger.recordOutput("ArmPivot/OriginalSetpointRad", setpointRad);
            TrapezoidProfile.State wantedState = new TrapezoidProfile.State(setpointRad, 0.0);

            if (lastSetpointRad == null || setpointRad != lastSetpointRad) {
                // Setpoint changed - shift setpoint profile into the future
                lookaheadState = profile.calculate(profileLookaheadTimeSec.get(), lookaheadState, wantedState);
            }
            lastSetpointRad = setpointRad;

            goalState = profile.calculate(Constants.loopPeriod, goalState, wantedState);
            lookaheadState = profile.calculate(Constants.loopPeriod, lookaheadState, wantedState);

            motor.setPositionRequest(lookaheadState.position);
        }

        // Logged every loop (even disabled) so setpoint vs measured can be graphed for tuning
        Logger.recordOutput("ArmPivot/ProfileSetpointRad", goalState.position);
        Logger.recordOutput("ArmPivot/LookaheadSetpointRad", lookaheadState.position);
        Logger.recordOutput("ArmPivot/PositionRad", motor.getPositionRad());
    }

    @AutoLogOutput(key = "ArmPivot/AtGoal")
    public boolean atGoal() {
        return Math.abs(motor.getPositionRad() - goal.setpointRad.getAsDouble()) <= positionToleranceRad;
    }

    public Command waitUntilAtGoal() {
        return Commands.waitUntil(this::atGoal);
    }
}
