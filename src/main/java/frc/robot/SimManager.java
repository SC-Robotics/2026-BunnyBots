package frc.robot;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import frc.lib.Util;
import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.drivesims.COTS;
import org.ironmaple.simulation.drivesims.SwerveDriveSimulation;
import org.ironmaple.simulation.drivesims.configs.DriveTrainSimulationConfig;
import org.ironmaple.simulation.drivesims.configs.SwerveModuleSimulationConfig;
import org.littletonrobotics.junction.Logger;

import static edu.wpi.first.units.Units.*;
import static frc.robot.subsystems.drive.DriveConstants.*;

public class SimManager {
    private static final RobotState robotState = RobotState.get();

    public final SwerveDriveSimulation driveSimulation = new SwerveDriveSimulation(
            DriveTrainSimulationConfig.Default()
                    .withGyro(COTS.ofNav2X())
                    .withSwerveModules(new SwerveModuleSimulationConfig(
                            driveGearbox,
                            turnGearbox,
                            driveGearRatio,
                            turnGearRatio,
                            Volts.of(0.1),
                            Volts.of(0.2),
                            Meters.of(driveConfig.wheelRadiusMeters()),
                            KilogramSquareMeters.of(0.02),
                            wheelCOF
                    ))
                    .withTrackLengthTrackWidth(Meters.of(driveConfig.trackLengthMeters()), Meters.of(driveConfig.trackWidthMeters()))
                    .withBumperSize(Meters.of(driveConfig.bumperLengthMeters()), Meters.of(driveConfig.bumperWidthMeters()))
                    .withRobotMass(Kilograms.of(robotMassKg)),
            // Real starting pose is specified in periodic
            new Pose2d()
    );

    private static SimManager instance;

    public static synchronized SimManager get() {
        if (instance == null) {
            instance = new SimManager();
        }

        return instance;
    }

    private SimManager() {
        if (instance != null) {
            Util.error("Duplicate SimManager created");
        }

        if (!BuildConstants.isSim) {
            Util.error("SimManager created when not in sim");
        } else {
            SimulatedArena.getInstance().addDriveTrainSimulation(driveSimulation);

            DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
            DriverStationSim.notifyNewData();
        }
    }

    private boolean setInitialPose = false;

    public void periodicBeforeNormalCode() {
        if (!setInitialPose) {
            robotState.setPose(new Pose2d(3, 3, new Rotation2d()));
            setInitialPose = true;
        }

        SimulatedArena.getInstance().simulationPeriodic();

        Logger.recordOutput("FieldSimulation/RobotPosition", driveSimulation.getSimulatedDriveTrainPose());
    }

    private static int nextCANId = 1;

    public static int getNewCANId() {
        return nextCANId++;
    }
}
