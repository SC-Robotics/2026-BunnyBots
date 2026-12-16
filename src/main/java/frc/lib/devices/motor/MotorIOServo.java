package frc.lib.devices.motor;

import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Servo;
import frc.lib.Util;
import frc.lib.network.LoggedTunablePIDF;
import frc.robot.Constants;

/**
 * Hobby (Arduino-style) servo on a roboRIO PWM port. The servo runs its own position loop,
 * so there are no gains and no velocity control. Position 0 rad = minimum pulse width.
 * <p>
 * The servo sends nothing back, so positionRad is an ESTIMATE: the commanded angle,
 * approached at {@link Config#maxSpeedRadPerSec}. Measure your servo's speed to make it match.
 */
public class MotorIOServo extends MotorIO {
    /**
     * @param channel           roboRIO PWM port
     * @param rangeRad          full travel of the servo (usually 180 deg, some are 270 deg)
     * @param maxSpeedRadPerSec only used for the position estimate. Datasheet "0.12 s/60 deg" ~= 8.7 rad/s
     * @param minPulseUs        pulse width at 0 rad (WPILib default 600)
     * @param maxPulseUs        pulse width at rangeRad (WPILib default 2400)
     */
    public record Config(int channel, double rangeRad, double maxSpeedRadPerSec, int minPulseUs, int maxPulseUs) {
        /** Standard 180 deg servo with WPILib's default 600-2400 us pulses */
        public Config(int channel, double maxSpeedRadPerSec) {
            this(channel, Units.degreesToRadians(180), maxSpeedRadPerSec, 600, 2400);
        }
    }

    private final Servo servo;
    private final Config config;

    private double commandedPositionRad;
    private double estimatedPositionRad;
    private double estimatedVelocityRadPerSec = 0.0;
    private boolean pulsesEnabled = false;

    public MotorIOServo(Config config, double initialPositionRad) {
        this.config = config;
        servo = new Servo(config.channel());
        servo.setBoundsMicroseconds(config.maxPulseUs(), 0, 0, 0, config.minPulseUs());

        commandedPositionRad = initialPositionRad;
        estimatedPositionRad = initialPositionRad;
    }

    @Override
    public void updateInputs(MotorIOInputsAutoLogged inputs) {
        if (pulsesEnabled) {
            double maxStep = config.maxSpeedRadPerSec() * Constants.loopPeriod;
            double step = MathUtil.clamp(commandedPositionRad - estimatedPositionRad, -maxStep, maxStep);
            estimatedPositionRad += step;
            estimatedVelocityRadPerSec = step / Constants.loopPeriod;
        } else {
            // No pulses: servo isn't driven (most go limp), assume it stays put
            estimatedVelocityRadPerSec = 0.0;
        }

        inputs.connected = true; // Can't detect over PWM
        inputs.positionRad = estimatedPositionRad;
        inputs.velocityRadPerSec = estimatedVelocityRadPerSec;
        inputs.appliedVolts = 0.0;
        inputs.statorCurrentAmps = 0.0;
        inputs.supplyCurrentAmps = 0.0;
        inputs.temperatureCelsius = 0.0;
    }

    /** Servos have no voltage control. Any voltage request stops sending pulses. */
    @Override
    public void setVoltageRequest(double volts) {
        servo.setDisabled();
        pulsesEnabled = false;
    }

    /** Feedforward is ignored, the servo closes its own loop. */
    @Override
    public void setPositionRequest(double setpointRad, double arbitraryFeedforwardVolts) {
        commandedPositionRad = MathUtil.clamp(setpointRad, 0.0, config.rangeRad());
        servo.set(commandedPositionRad / config.rangeRad());
        pulsesEnabled = true;
    }

    @Override
    public void setVelocityRequest(double setpointRadPerSec, double arbitraryFeedforwardVolts) {
        Util.error("Servos don't support velocity control. Use setPositionRequest with a profiled setpoint");
    }

    @Override
    public void setFollowRequest(MotorIO leaderIO, MotorAlignmentValue alignment) {
        Util.error("Servos can't follow. Send the same position request to both");
    }

    @Override
    public void setPositionGains(LoggedTunablePIDF newGains) {
        // Servo has its own internal position loop
    }

    @Override
    public void setVelocityGains(LoggedTunablePIDF newGains) {
    }

    @Override
    public void setNeutralMode(NeutralModeValue neutralMode) {
    }

    /** No encoder: this just resets the position estimate. */
    @Override
    public void setEncoderPosition(double positionRad) {
        estimatedPositionRad = positionRad;
    }
}
