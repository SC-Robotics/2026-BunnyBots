package frc.lib.devices.motor;

import com.ctre.phoenix6.sim.TalonFXSimState;
import com.revrobotics.sim.SparkMaxSim;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import edu.wpi.first.wpilibj.simulation.ElevatorSim;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import frc.robot.Constants;
import lombok.AccessLevel;
import lombok.RequiredArgsConstructor;

import java.util.function.DoubleConsumer;
import java.util.function.DoubleSupplier;

@RequiredArgsConstructor(access = AccessLevel.PRIVATE)
public class MechanismSim {
    private final double gearRatio;
    private final DoubleConsumer iterate;
    private final DoubleSupplier mechanismPositionRad;
    private final DoubleSupplier mechanismVelocityRadPerSec;
    public final DoubleConsumer setMechanismPositionRad;

    public double getPositionRad() {
        return mechanismPositionRad.getAsDouble();
    }

    public double getVelocityRadPerSec() {
        return mechanismVelocityRadPerSec.getAsDouble();
    }

    public void update(TalonFXSimState talonSim) {
        // https://v6.docs.ctr-electronics.com/en/latest/docs/api-reference/simulation/simulation-intro.html

        talonSim.setSupplyVoltage(RobotController.getBatteryVoltage());

        // use the motor voltage to calculate new position and velocity
        // using WPILib's DCMotorSim class for physics simulation
        iterate.accept(talonSim.getMotorVoltage());

        // apply the new rotor position and velocity to the TalonFX;
        // note that this is rotor position/velocity (before gear ratio), but
        // DCMotorSim returns mechanism position/velocity (after gear ratio)
        talonSim.setRawRotorPosition(Units.radiansToRotations(mechanismPositionRad.getAsDouble()) * gearRatio);
        talonSim.setRotorVelocity(Units.radiansToRotations(mechanismVelocityRadPerSec.getAsDouble()) * gearRatio);
    }

    public void update(SparkMaxSim sparkSim) {
        // https://docs.revrobotics.com/revlib/spark/sim/simulation-getting-started

        // update the simulation of what our mechanism is doing
        iterate.accept(sparkSim.getAppliedOutput() * RobotController.getBatteryVoltage());

        // update the spark max
        sparkSim.iterate(
                // we don't need to convert to RPM here because we do that in the spark max config
                mechanismVelocityRadPerSec.getAsDouble(),
                RobotController.getBatteryVoltage(),
                Constants.loopPeriod
        );
        // we also have to separately set the position and velocity so that the rev motor sim doesn't
        // get out of sync with the wpilib sim
        // in typical REV fashion, the docs say to use the rotor position/velocity but using that
        // yields incorrect values. using mechanism position/velocity is actually correct
        sparkSim.setPosition(mechanismPositionRad.getAsDouble());
        sparkSim.setVelocity(mechanismVelocityRadPerSec.getAsDouble());
    }

    @FunctionalInterface
    public interface Builder {
        MechanismSim build(DCMotor motor, double initialPositionRad, double gearRatio);
    }

    public static Builder roller(
            double JKgMetersSquared
    ) {
        return (motor, initialPositionRad, gearRatio) -> {
            DCMotorSim motorSim = new DCMotorSim(
                    LinearSystemId.createDCMotorSystem(motor, JKgMetersSquared, gearRatio),
                    motor,
                    0.004,
                    0.001
            );
            motorSim.setAngle(initialPositionRad);
            return new MechanismSim(
                    gearRatio,
                    (inputVoltage) -> {
                        motorSim.setInputVoltage(inputVoltage);
                        motorSim.update(Constants.loopPeriod);
                    },
                    motorSim::getAngularPositionRad,
                    motorSim::getAngularVelocityRadPerSec,
                    motorSim::setAngle
            );
        };
    }

    /**
     * Rope/belt elevator on a drum. Mechanism position is drum radians (height = rad * drumRadius),
     * so set the motor's gear ratio to motor rotations per drum rotation.
     */
    public static Builder elevator(
            double carriageMassKg,
            double drumRadiusMeters,
            double minHeightMeters,
            double maxHeightMeters,
            boolean simulateGravity
    ) {
        return (motor, initialPositionRad, gearRatio) -> {
            ElevatorSim elevatorSim = new ElevatorSim(
                    motor,
                    gearRatio,
                    carriageMassKg,
                    drumRadiusMeters,
                    minHeightMeters,
                    maxHeightMeters,
                    simulateGravity,
                    initialPositionRad * drumRadiusMeters
            );
            return new MechanismSim(
                    gearRatio,
                    (inputVoltage) -> {
                        elevatorSim.setInputVoltage(inputVoltage);
                        elevatorSim.update(Constants.loopPeriod);
                    },
                    () -> elevatorSim.getPositionMeters() / drumRadiusMeters,
                    () -> elevatorSim.getVelocityMetersPerSecond() / drumRadiusMeters,
                    mechanismPositionRad -> elevatorSim.setState(mechanismPositionRad * drumRadiusMeters, 0.0)
            );
        };
    }

    public static Builder arm(
            double JKgMetersSquared,
            double armLength,
            double minAngleRads,
            double maxAngleRads,
            boolean simulateGravity
    ) {
        return (motor, initialPositionRad, gearRatio) -> {
            SingleJointedArmSim armSim = new SingleJointedArmSim(
                    motor,
                    gearRatio,
                    JKgMetersSquared,
                    armLength,
                    minAngleRads,
                    maxAngleRads,
                    simulateGravity,
                    initialPositionRad,
                    0.004,
                    0.001
            );
            return new MechanismSim(
                    gearRatio,
                    (inputVoltage) -> {
                        armSim.setInputVoltage(inputVoltage);
                        armSim.update(Constants.loopPeriod);
                    },
                    armSim::getAngleRads,
                    armSim::getVelocityRadPerSec,
                    mechanismPositionRad -> armSim.setState(mechanismPositionRad, 0.0)
            );
        };
    }
}
