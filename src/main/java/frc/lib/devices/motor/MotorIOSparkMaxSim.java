package frc.lib.devices.motor;

import com.revrobotics.sim.SparkAbsoluteEncoderSim;
import com.revrobotics.sim.SparkMaxSim;
import com.revrobotics.spark.ClosedLoopSlot;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.DCMotor;
import frc.robot.SimManager;

public class MotorIOSparkMaxSim extends MotorIOSparkMax {
    private final SparkMaxSim sparkSim;
    private final MechanismSim mechanismSim;
    private final SparkAbsoluteEncoderSim absoluteEncoderSim;

    public MotorIOSparkMaxSim(CtrlSparkMaxConfig config, double initialPositionRad, MechanismSim.Builder mechanismSimBuilder) {
        super(SimManager.getNewCANId(), config, initialPositionRad);

        // A single neo is usually not correct, but it's good enough for sim
        DCMotor motor = DCMotor.getNEO(1);
        sparkSim = new SparkMaxSim(spark, motor);

        mechanismSim = mechanismSimBuilder.build(motor, initialPositionRad, config.getGearRatio());
        absoluteEncoderSim = absoluteEncoder != null ? new SparkAbsoluteEncoderSim(spark) : null;
        updateAbsoluteEncoderSim();
    }

    @Override
    public void updateInputs(MotorIOInputsAutoLogged inputs) {
        mechanismSim.update(sparkSim);
        updateAbsoluteEncoderSim();

        super.updateInputs(inputs);
    }

    private void updateAbsoluteEncoderSim() {
        if (absoluteEncoderSim != null) {
            double rawPositionRad = MathUtil.inputModulus(mechanismSim.getPositionRad() + absoluteEncoderOffsetRad, 0.0, 2 * Math.PI);
            absoluteEncoderSim.setPosition(rawPositionRad);
            absoluteEncoderSim.setVelocity(mechanismSim.getVelocityRadPerSec());
            // REVLib's sim closed loop always reads the primary encoder, even with kAbsoluteEncoder feedback.
            // Feed it the absolute angle so sim matches the real Spark (only matters in sim)
            sparkSim.setPosition(rawPositionRad);
        }
    }

    @Override
    public void setEncoderPosition(double positionRad) {
        mechanismSim.setMechanismPositionRad.accept(positionRad);

        super.setEncoderPosition(positionRad);
    }

    @Override
    public void setVelocityRequest(double setpointRadPerSec, double arbitraryFeedforwardVolts) {
        // REVLib doesn't include kV when simulating. This is a bug with REVLib.
        // To work around the bug, just calculate the kV term ourselves.
        // See also https://github.com/REVrobotics/REV-Software-Binaries/issues/29
        double ffkV = setpointRadPerSec * spark.configAccessor.closedLoop.feedForward.getkV(ClosedLoopSlot.kSlot1);

        super.setVelocityRequest(setpointRadPerSec, arbitraryFeedforwardVolts + ffkV);
    }
}
