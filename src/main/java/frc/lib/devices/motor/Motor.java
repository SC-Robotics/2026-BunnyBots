package frc.lib.devices.motor;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.Alert;
import frc.lib.EnergyLogger;
import frc.lib.devices.device.Device;
import frc.lib.network.LoggedTunablePIDF;
import frc.robot.BuildConstants;
import lombok.Getter;

public class Motor extends Device<MotorIO, MotorIOInputsAutoLogged> {
    private static final EnergyLogger energyLogger = EnergyLogger.get();

    private LoggedTunablePIDF positionGains = null;
    private LoggedTunablePIDF velocityGains = null;

    private PIDController positionController = null;

    private final Alert highTemperatureAlert;
    private final Alert emergencyStoppedAlert;

    private Motor(String name, MotorIO io) {
        super(name, io, new MotorIOInputsAutoLogged());

        highTemperatureAlert = new Alert(name + " temperature is high.", Alert.AlertType.kWarning);
        emergencyStoppedAlert = new Alert(name + " is emergency stopped.", Alert.AlertType.kError);
    }

    public static Motor createSparkMax(String name, int canID, CtrlSparkMaxConfig config, double initialPositionRad, MechanismSim.Builder mechanismSimBuilder) {
        return new Motor(name, switch (BuildConstants.mode) {
            case REAL -> new MotorIOSparkMax(canID, config, initialPositionRad);
            case SIM -> new MotorIOSparkMaxSim(config, initialPositionRad, mechanismSimBuilder);
            case REPLAY -> new MotorIOReplay();
        });
    }

    /**
     * Hobby (Arduino-style) servo plugged straight into a roboRIO PWM port.
     * Only {@link #setPositionRequest} and {@link #setVoltageRequest} (any value = stop pulses) work.
     * There is no feedback, so the reported position is an estimate (see {@link MotorIOServo}).
     */
    public static Motor createServo(String name, MotorIOServo.Config config, double initialPositionRad) {
        return new Motor(name, switch (BuildConstants.mode) {
            // WPILib's Servo class works in sim too, so REAL and SIM share the same IO
            case REAL, SIM -> new MotorIOServo(config, initialPositionRad);
            case REPLAY -> new MotorIOReplay();
        });
    }

    /**
     * Example of creating a TalonFXConfiguration with common settings:
     * <pre>
     * new TalonFXConfiguration()
     *     .withMotorOutput(new MotorOutputConfigs()
     *         .withNeutralMode(NeutralModeValue.Brake)
     *         .withInverted(InvertedValue.CounterClockwise_Positive))
     *     .withCurrentLimits(new CurrentLimitsConfigs()
     *         .withStatorCurrentLimit(90)
     *         .withSupplyCurrentLimit(50))
     *     .withFeedback(new FeedbackConfigs()
     *         .withSensorToMechanismRatio(5))
     * </pre>
     */
    public static Motor createTalonFX(String name, int canID, boolean useCANivore, TalonFXConfiguration config, double initialPositionRad, MechanismSim.Builder mechanismSimBuilder) {
        return new Motor(name, switch (BuildConstants.mode) {
            case REAL -> new MotorIOTalonFX(canID, useCANivore, config, initialPositionRad);
            case SIM -> new MotorIOTalonFXSim(config, initialPositionRad, mechanismSimBuilder);
            case REPLAY -> new MotorIOReplay();
        });
    }

    public Motor withPositionGains(LoggedTunablePIDF gains) {
        positionGains = gains;
        setPositionGains();
        return this;
    }

    private void setPositionGains() {
        System.out.println("Setting " + name + " position gains to " + positionGains);
        io.setPositionGains(positionGains);
        // Wrapping PID isn't currently supported. You shouldn't need it anyways
        positionController = positionGains.toPID();
    }

    public Motor withVelocityGains(LoggedTunablePIDF gains) {
        velocityGains = gains;
        setVelocityGains();
        return this;
    }

    private void setVelocityGains() {
        System.out.println("Setting " + name + " velocity gains to " + velocityGains);
        io.setVelocityGains(velocityGains);
    }

    @Override
    protected void updateAndProcessInputs() {
        super.updateAndProcessInputs();

        highTemperatureAlert.set(hasHighTemperature());

        if (positionGains != null && positionGains.hasChanged()) {
            setPositionGains();
        }

        if (velocityGains != null && velocityGains.hasChanged()) {
            setVelocityGains();
        }

        energyLogger.reportPowerUsage(name, isConnected() ? getAppliedVolts() * getSupplyCurrentAmps() : 0.0);
    }

    @Override
    public boolean isConnected() {
        return inputs.connected;
    }

    public double getPositionRad() {
        return inputs.positionRad;
    }

    public double getVelocityRadPerSec() {
        return inputs.velocityRadPerSec;
    }

    public double getAppliedVolts() {
        return inputs.appliedVolts;
    }

    public double getStatorCurrentAmps() {
        return inputs.statorCurrentAmps;
    }

    public double getSupplyCurrentAmps() {
        return inputs.supplyCurrentAmps;
    }

    public double getTemperatureCelsius() {
        return inputs.temperatureCelsius;
    }

    public boolean hasHighTemperature() {
        return getTemperatureCelsius() > 50.0;
    }

    @Getter
    private boolean emergencyStopped = false;

    public void emergencyStop() {
        emergencyStop(null);
    }

    public void emergencyStop(NeutralModeValue emergencyStopNeutralMode) {
        if (!emergencyStopped) {
            System.out.println("Emergency stopping " + name);
            setVoltageRequest(0.0);
            if (emergencyStopNeutralMode != null) {
                setNeutralMode(emergencyStopNeutralMode);
            }
            emergencyStopped = true;
            emergencyStoppedAlert.set(true);
        }
    }

    public void undoEmergencyStop() {
        undoEmergencyStop(null);
    }

    public void undoEmergencyStop(NeutralModeValue normalNeutralMode) {
        if (emergencyStopped) {
            System.out.println("Undoing emergency stop for " + name);
            if (normalNeutralMode != null) {
                setNeutralMode(normalNeutralMode);
            }
            reinstateFollower.run();
            emergencyStopped = false;
            emergencyStoppedAlert.set(false);
        }
    }

    public void setVoltageRequest(double volts) {
        if (!emergencyStopped) {
            io.setVoltageRequest(volts);
        }
    }

    public void setPositionRequest(double setpointRad) {
        if (!emergencyStopped) {
            io.setPositionRequest(setpointRad, 0.0);
        }
    }

    public void setVelocityRequest(double setpointRadPerSec) {
        if (!emergencyStopped) {
            io.setVelocityRequest(setpointRadPerSec, 0.0);
        }
    }

    public void setMotionProfileRequest(double positionSetpointRad, double velocitySetpointRadPerSec) {
        if (!emergencyStopped) {
            io.setVelocityRequest(
                    velocitySetpointRadPerSec,
                    positionController.calculate(getPositionRad(), positionSetpointRad)
            );
        }
    }

    /** Used to re-enable following after emergency stop is disabled. */
    private Runnable reinstateFollower = () -> {};

    /**
     * NOTE: BLOCKS THE MAIN THREAD!!! ONLY CALL ON STARTUP!!!!
     */
    public Motor withFollowRequest(Motor leader, MotorAlignmentValue alignment) {
        reinstateFollower = () -> {
            System.out.println("Making " + name + " follow " + leader.name);
            io.setFollowRequest(leader.io, alignment);
        };
        reinstateFollower.run();
        return this;
    }

    public void setNeutralMode(NeutralModeValue neutralMode) {
        System.out.println("Setting " + name + " neutral mode to " + neutralMode);
        io.setNeutralMode(neutralMode);
    }

    /**
     * NOTE: The position will not instantly change!! Keep this in mind!
     * You may want to add a delay before returning to closed loop control
     * so that the motor does not attempt to move to an invalid position
     */
    public void setEncoderPosition(double positionRad) {
        System.out.println("Setting " + name + " encoder position to " + positionRad);
        io.setEncoderPosition(positionRad);
    }
}
