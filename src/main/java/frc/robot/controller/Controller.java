package frc.robot.controller;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.lib.AllianceFlipUtil;
import frc.lib.Util;
import frc.lib.subsystem.Periodic;
import frc.robot.BuildConstants;
import lombok.Getter;
import org.littletonrobotics.junction.Logger;

import static frc.robot.subsystems.drive.DriveConstants.*;

public class Controller implements Periodic {
    private final CommandXboxController xbox = new CommandXboxController(0);
    private final Alert disconnectedAlert = new Alert("Controller is not connected!", Alert.AlertType.kError);

    @Getter
    private Rotation2d driveLinearDirection = new Rotation2d();
    /** Between 0 and 1 */
    @Getter
    private double driveLinearMagnitude = 0.0;
    /** Between -1 and 1 */
    @Getter
    private double driveAngularMagnitude = 0.0;

    private static Controller instance;

    public static synchronized Controller get() {
        if (instance == null) {
            instance = new Controller();
        }

        return instance;
    }

    private Controller() {
        if (instance != null) {
            Util.error("Duplicate Controller created");
        }
    }

    @Override
    public void periodicBeforeCommands() {
        disconnectedAlert.set(!xbox.isConnected());

        updateDriveSetpoint();
    }

    private void updateDriveSetpoint() {
        // https://docs.wpilib.org/en/stable/docs/software/basic-programming/coordinate-system.html
        // forward on joystick is negative y - we want positive x for forward
        double x = -xbox.getLeftY();
        // right on joystick is positive x - we want negative y for right
        double y = -xbox.getLeftX();
        // right on joystick is positive x - we want negative x for right (CCW is positive)
        double omega = -xbox.getRightX();

        if (BuildConstants.isSimOrReplay) {
            Logger.recordOutput("Controller/Drive/Suppliers/X", x);
            Logger.recordOutput("Controller/Drive/Suppliers/Y", y);
            Logger.recordOutput("Controller/Drive/Suppliers/Omega", omega);
        }

        driveLinearMagnitude = MathUtil.clamp(MathUtil.applyDeadband(Math.hypot(x, y), joystickDriveDeadband), -1, 1);
        driveLinearMagnitude = driveLinearMagnitude * driveLinearMagnitude;

        driveAngularMagnitude = MathUtil.applyDeadband(omega, joystickDriveDeadband);
        driveAngularMagnitude = Math.copySign(driveAngularMagnitude * driveAngularMagnitude, driveAngularMagnitude);

        // Scale linear magnitude by omega - when going full omega, want half linear
        driveLinearMagnitude *= MathUtil.clamp(1.0 - Math.abs(driveAngularMagnitude * 0.5), 0.5, 1.0);

        // If x and y are both 0, Rotation2d will not be happy
        if (x != 0 || y != 0) {
            driveLinearDirection = new Rotation2d(x, y);
            if (AllianceFlipUtil.shouldFlip()) {
                driveLinearDirection = driveLinearDirection.plus(Rotation2d.k180deg);
            }
        }
        // If linear magnitude is 0, just keep the old linear direction

        if (BuildConstants.isSimOrReplay) {
            Logger.recordOutput("Controller/Drive/LinearMagnitude", driveLinearMagnitude);
            Logger.recordOutput("Controller/Drive/LinearDirection", driveLinearDirection);
            Logger.recordOutput("Controller/Drive/AngularMagnitude", driveAngularMagnitude);
        }
    }

    public ChassisSpeeds getDriveFieldRelativeSpeeds() {
        Translation2d linearSetpoint = new Translation2d(
                driveLinearMagnitude * driveConfig.maxVelocityMetersPerSec(),
                driveLinearDirection
        );

        return new ChassisSpeeds(
                linearSetpoint.getX(),
                linearSetpoint.getY(),
                driveAngularMagnitude * joystickMaxAngularSpeedRadPerSec
        );
    }

    public Trigger a() {
        return xbox.a();
    }

    public Trigger b() {
        return xbox.b();
    }

    public Trigger x() {
        return xbox.x();
    }

    public Trigger y() {
        return xbox.y();
    }

    public Trigger leftBumper() {
        return xbox.leftBumper();
    }

    public Trigger rightBumper() {
        return xbox.rightBumper();
    }
}
