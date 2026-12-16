package frc.lib.devices.motor;

import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.revrobotics.AbsoluteEncoder;
import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.*;
import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.filter.Debouncer;
import frc.lib.Util;
import frc.lib.network.LoggedTunablePIDF;

import java.util.function.DoubleSupplier;

import static frc.lib.SparkUtil.*;

public class MotorIOSparkMax extends MotorIO {
    private static final ClosedLoopSlot positionSlot = ClosedLoopSlot.kSlot0;
    private static final ClosedLoopSlot velocitySlot = ClosedLoopSlot.kSlot1;

    // Hardware objects
    protected final SparkMax spark;
    private final RelativeEncoder encoder;
    /** null when the mechanism has no absolute encoder */
    protected final AbsoluteEncoder absoluteEncoder;
    protected final double absoluteEncoderOffsetRad;
    private final SparkMaxConfig config;

    // Closed loop controllers
    private final SparkClosedLoopController controller;

    // Connection debouncers
    private final Debouncer connectedDebounce = new Debouncer(0.5);

    public MotorIOSparkMax(int canID, CtrlSparkMaxConfig config, double initialPositionRad) {
        spark = new SparkMax(canID, SparkLowLevel.MotorType.kBrushless);
        encoder = spark.getEncoder();
        absoluteEncoder = config.getAbsoluteEncoderOffsetRad() != null ? spark.getAbsoluteEncoder() : null;
        absoluteEncoderOffsetRad = config.getAbsoluteEncoderOffsetRad() != null ? config.getAbsoluteEncoderOffsetRad() : 0.0;
        controller = spark.getClosedLoopController();

        // Configure motor
        this.config = config.getInner();
        tryUntilOk(5, () -> spark.configure(
                this.config,
                ResetMode.kResetSafeParameters,
                PersistMode.kPersistParameters
        ));
        tryUntilOk(5, () -> encoder.setPosition(initialPositionRad));
    }

    @Override
    public void updateInputs(MotorIOInputsAutoLogged inputs) {
        sparkStickyFault = hasFault(spark);
        if (absoluteEncoder != null) {
            ifOk(spark, absoluteEncoder::getPosition, (value) -> inputs.positionRad = MathUtil.angleModulus(value - absoluteEncoderOffsetRad));
            ifOk(spark, absoluteEncoder::getVelocity, (value) -> inputs.velocityRadPerSec = value);
        } else {
            ifOk(spark, encoder::getPosition, (value) -> inputs.positionRad = value);
            ifOk(spark, encoder::getVelocity, (value) -> inputs.velocityRadPerSec = value);
        }
        ifOk(
                spark,
                new DoubleSupplier[]{spark::getAppliedOutput, spark::getBusVoltage},
                (values) -> inputs.appliedVolts = values[0] * values[1]
        );
        ifOk(spark, spark::getOutputCurrent, (value) -> {
            inputs.statorCurrentAmps = value;
            inputs.supplyCurrentAmps = value;
        });
        ifOk(spark, spark::getMotorTemperature, (value) -> inputs.temperatureCelsius = value);
        inputs.connected = connectedDebounce.calculate(!sparkStickyFault);
    }

    @Override
    public void setVoltageRequest(double volts) {
        spark.setVoltage(volts);
    }

    @Override
    public void setPositionRequest(double setpointRad, double arbitraryFeedforwardVolts) {
        if (absoluteEncoder != null) {
            // Convert mechanism angle to raw absolute encoder angle
            setpointRad = MathUtil.inputModulus(setpointRad + absoluteEncoderOffsetRad, 0.0, 2 * Math.PI);
        }
        controller.setSetpoint(
                setpointRad,
                SparkBase.ControlType.kPosition,
                positionSlot,
                arbitraryFeedforwardVolts,
                SparkClosedLoopController.ArbFFUnits.kVoltage
        );
    }

    @Override
    public void setVelocityRequest(double setpointRadPerSec, double arbitraryFeedforwardVolts) {
        controller.setSetpoint(
                setpointRadPerSec,
                SparkBase.ControlType.kVelocity,
                velocitySlot,
                arbitraryFeedforwardVolts,
                SparkClosedLoopController.ArbFFUnits.kVoltage
        );
    }

    @Override
    public void setFollowRequest(MotorIO leaderIO, MotorAlignmentValue alignment) {
        if (leaderIO instanceof MotorIOSparkMax sparkLeaderIO) {
            config.follow(sparkLeaderIO.spark, alignment == MotorAlignmentValue.Opposed);
            tryUntilOk(5, () -> spark.configure(
                    config,
                    ResetMode.kResetSafeParameters,
                    PersistMode.kPersistParameters
            ));
        } else {
            Util.error("Unable to follow a MotorIO of type other than MotorIOSparkMax");
        }
    }

    @Override
    public void setPositionGains(LoggedTunablePIDF newGains) {
        var newConfig = new SparkMaxConfig();
        newGains.applySpark(newConfig.closedLoop, positionSlot);
        tryUntilOkAsync(5, () -> spark.configure(
                newConfig,
                ResetMode.kNoResetSafeParameters,
                PersistMode.kPersistParameters
        ));
    }

    @Override
    public void setVelocityGains(LoggedTunablePIDF newGains) {
        var newConfig = new SparkMaxConfig();
        newGains.applySpark(newConfig.closedLoop, velocitySlot);
        tryUntilOkAsync(5, () -> spark.configure(
                newConfig,
                ResetMode.kNoResetSafeParameters,
                PersistMode.kPersistParameters
        ));
    }

    @Override
    public void setNeutralMode(NeutralModeValue neutralMode) {
        var newConfig = new SparkMaxConfig()
                .idleMode(switch (neutralMode) {
                    case Coast -> SparkBaseConfig.IdleMode.kCoast;
                    case Brake -> SparkBaseConfig.IdleMode.kBrake;
                });
        tryUntilOkAsync(5, () -> spark.configure(
                newConfig,
                ResetMode.kNoResetSafeParameters,
                PersistMode.kPersistParameters
        ));
    }

    @Override
    public void setEncoderPosition(double positionRad) {
        if (absoluteEncoder != null) {
            Util.error("Can't set the position of an absolute encoder, change its offset instead");
            return;
        }
        tryUntilOkAsync(5, () -> encoder.setPosition(positionRad));
    }
}
