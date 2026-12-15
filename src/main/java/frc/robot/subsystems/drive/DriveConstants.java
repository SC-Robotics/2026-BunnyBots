package frc.robot.subsystems.drive;

import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import com.pathplanner.lib.config.RobotConfig;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import frc.lib.network.LoggedTunableNumber;
import frc.lib.network.LoggedTunablePIDF;
import frc.robot.BuildConstants;
import frc.robot.subsystems.drive.constraints.DriveConstraints;

public class DriveConstants {
    public static final LoggedTunablePIDF headingOverrideGains = new LoggedTunablePIDF("Drive/HeadingOverrideGains").withP(5);

    public static final boolean disableDriving = false;
    public static final boolean disableGyro = false;
    static final boolean useHighFrequencyOdometry = true;

    static final double odometryPositionDeltaDiscardMeters = Units.inchesToMeters(8);
    static final double odometryGyroRotationDeltaDiscardRad = Units.degreesToRadians(20);

    public static final DriveConfig driveConfig = new DriveConfig(
            // TO TUNE WHEEL RADIUS: Place robot on carpet and use wheel radius characterization auto.
            // Output will be in AdvantageScope under Drive/WheelRadiusCharacterization.
            Units.inchesToMeters(1.526933),
            Units.inchesToMeters(11.0),
            Units.inchesToMeters(11.0),
            Units.inchesToMeters(11.0),
            Units.inchesToMeters(11.0),
            4.47344
    );

    /**
     * FL, FR, BL, BR
     */
    public static final Translation2d[] moduleTranslations = new Translation2d[]{
            new Translation2d(driveConfig.trackLengthMeters / 2.0, driveConfig.trackWidthMeters / 2.0),
            new Translation2d(driveConfig.trackLengthMeters / 2.0, -driveConfig.trackWidthMeters / 2.0),
            new Translation2d(-driveConfig.trackLengthMeters / 2.0, driveConfig.trackWidthMeters / 2.0),
            new Translation2d(-driveConfig.trackLengthMeters / 2.0, -driveConfig.trackWidthMeters / 2.0)
    };

    public static final double drivebaseRadiusMeters = Math.hypot(driveConfig.trackLengthMeters / 2.0, driveConfig.trackWidthMeters / 2.0);

    /** Maximum angular velocity of the whole drivetrain if all drive motors/wheels are going at full speed. */
    public static final double maxAngularVelocityRadPerSec = driveConfig.maxVelocityMetersPerSec() / drivebaseRadiusMeters;

    public static final DriveConstraints defaultMoveToConstraints = new DriveConstraints(
            new LoggedTunableNumber("Drive/MoveTo/MaxLinearVelocity", driveConfig.maxVelocityMetersPerSec()),
            new LoggedTunableNumber("Drive/MoveTo/MaxLinearAcceleration", 10.0),
            new LoggedTunableNumber("Drive/MoveTo/MaxAngularVelocity", 9),
            new LoggedTunableNumber("Drive/MoveTo/MaxAngularAcceleration", 30.0)
    );

    public static final MoveToConfig moveToConfig = new MoveToConfig(
            new LoggedTunablePIDF("Drive/MoveTo/Linear").withP(3.0).withD(0.02),
            new LoggedTunableNumber("Drive/MoveTo/LinearPositionTolerance", 0.05),
            new LoggedTunableNumber("Drive/MoveTo/LinearVelocityToleranceMeters", 0.2),
            new LoggedTunablePIDF("Drive/MoveTo/Angular").withP(4.0).withD(0.02),
            new LoggedTunableNumber("Drive/MoveTo/AngularPositionTolerance", Units.degreesToRadians(3)),
            new LoggedTunableNumber("Drive/MoveTo/AngularVelocityTolerance", Units.degreesToRadians(10))
    );

    /** Must be below maxAngularVelocityRadPerSec */
    public static final double joystickMaxAngularSpeedRadPerSec = Units.degreesToRadians(250);
    public static final double joystickDriveDeadband = 0.05;

    // REV MAXSwerve: Spark Flex + Vortex drive, Spark Max + NEO 550 turn,
    // through bore absolute encoder plugged into the turn Spark Max
    /** MAXSwerve with 14 pinion teeth and 22 spur teeth */
    public static final double driveGearRatio = (45.0 * 22.0) / (14.0 * 15.0);
    /** Only used by simulation, turn control runs on the absolute encoder */
    public static final double turnGearRatio = 9424.0 / 203.0;
    public static final DCMotor driveGearbox = DCMotor.getNeoVortex(1);
    public static final DCMotor turnGearbox = DCMotor.getNeo550(1);

    static final ModuleConfig moduleConfig = switch (BuildConstants.mode) {
        // TO TUNE DRIVE GAINS: Use go forward at 1 m/s characterization auto and tune until you get 1 m/s.
        // After that, move to 2 m/s and make sure you get 2 m/s, and do the same thing for 3 m/s and 4 m/s.
        // TO TUNE TURN GAINS: Put robot on ground. Disable driving with the constant. Tune the PID with teleop.
        // TO TUNE DRIVE CURRENT LIMIT: Put the robot against a wall while having it on carpet and run the slip
        // current characterization auto. Output will be in console in AdvantageScope.
        // Drive gains are in volts per wheel rad/sec, turn gains are in volts per wheel rad
        case REAL, REPLAY -> new ModuleConfig(
                new LoggedTunablePIDF("Drive/DriveGains")
                        .withS(0.005, StaticFeedforwardSignValue.UseVelocitySign)
                        .withV(0.09)
                        .withA(0.004),
                new LoggedTunablePIDF("Drive/TurnRelativeGains")
                        .withP(4)
                        .withD(0.04),
                false,
                true,
                50,
                20
        );
        case SIM -> new ModuleConfig(
                new LoggedTunablePIDF("Drive/DriveGains")
                        .withP(0.05)
                        .withV(0.0789),
                new LoggedTunablePIDF("Drive/TurnGains")
                        .withP(8.0),
                false,
                true,
                50,
                20
        );
    };

    static ModuleIO[] createModuleIO() {
        return switch (BuildConstants.mode) {
            // TO CALIBRATE ABSOLUTE ENCODER OFFSETS:
            // 1. Put robot on robot cart
            // 2. Turn on coast override
            // 3. Rotate each module so the wheel points straight forward, with the gear facing the same
            // way on every module (pushing the robot forward should make the drive position more POSITIVE).
            // 4. Use a long aluminum tube to press up against the sides of the wheels and ensure
            // that they are pointing perfectly straight.
            // 5. For each module, copy the value in "/Inputs/Drive/Module<INDEX>/TurnAbsolutePositionRad"
            // to the absolute encoder offset parameter in the IO layer constructor.
            // Module order: FL, FR, BL, BR
            case REAL -> new ModuleIO[]{
                    new ModuleIOSpark(11, 12, 0.221),
                    new ModuleIOSpark(14, 13, 1.845),
                    new ModuleIOSpark(17, 3, -1.207),
                    new ModuleIOSpark(15, 16, -0.901),
            };
            case SIM -> new ModuleIO[]{
                    new ModuleIOSim(0),
                    new ModuleIOSim(1),
                    new ModuleIOSim(2),
                    new ModuleIOSim(3)
            };
            case REPLAY -> new ModuleIO[]{new ModuleIO(), new ModuleIO(), new ModuleIO(), new ModuleIO()};
        };
    }

    static GyroIO createGyroIO() {
        return switch (BuildConstants.mode) {
            // Swap to new GyroIOPigeon2(9) if using a Pigeon 2
            case REAL -> new GyroIONavX();
            case SIM -> new GyroIOSim();
            case REPLAY -> new GyroIO();
        };
    }

    // PathPlanner configuration
    public static final double robotMassKg = 74.088;
    public static final double robotMOI = 6.883;
    public static final double wheelCOF = 1.2;
    public static final RobotConfig ppConfig = new RobotConfig(
            robotMassKg,
            robotMOI,
            new com.pathplanner.lib.config.ModuleConfig(
                    driveConfig.wheelRadiusMeters(),
                    driveConfig.maxVelocityMetersPerSec(),
                    wheelCOF,
                    driveGearbox.withReduction(driveGearRatio),
                    moduleConfig.driveCurrentLimit(),
                    1
            ),
            moduleTranslations
    );

    public record MoveToConfig(
            LoggedTunablePIDF linearGains,
            LoggedTunableNumber linearPositionToleranceMeters,
            LoggedTunableNumber linearVelocityToleranceMetersPerSec,
            LoggedTunablePIDF angularGains,
            LoggedTunableNumber angularPositionToleranceRad,
            LoggedTunableNumber angularVelocityToleranceRadPerSec
    ) {
    }

    public record DriveConfig(
            double wheelRadiusMeters,
            // Width = Y axis
            // Length = X axis
            double trackWidthMeters, // Measured from the center of the swerve wheels
            double trackLengthMeters,
            double bumperWidthMeters,
            double bumperLengthMeters,
            double maxVelocityMetersPerSec // Maximum velocity of module
    ) {
    }

    record ModuleConfig(
            LoggedTunablePIDF driveGains,
            LoggedTunablePIDF turnGains,
            boolean turnInverted,
            boolean turnEncoderInverted,
            int driveCurrentLimit, // AKA current that causes wheel slip
            int turnCurrentLimit
    ) {
    }
}
