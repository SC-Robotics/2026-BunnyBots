package frc.robot;

import com.pathplanner.lib.auto.AutoBuilder;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.lib.CANLogger;
import frc.lib.EnergyLogger;
import frc.lib.devices.device.DeviceManager;
import frc.robot.controller.Controller;
import frc.robot.subsystems.armpivot.ArmPivot;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.grabber.Grabber;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

import java.util.OptionalDouble;

public class RobotContainer {
    // Order of initialization matters! Drive depends on RobotState, Controller and OperatorDashboard
    public final DeviceManager deviceManager = DeviceManager.get();
    public final RobotState robotState = RobotState.get();
    public final OperatorDashboard operatorDashboard = OperatorDashboard.get();
    public final Controller controller = Controller.get();
    public final Drive drive = Drive.get();
    public final Elevator elevator = Elevator.get();
    public final ArmPivot armPivot = ArmPivot.get();
    public final Grabber grabber = Grabber.get();
    public final CANLogger canLogger = CANLogger.get();
    public final EnergyLogger energyLogger = EnergyLogger.get();

    private final LoggedDashboardChooser<Command> autoChooser;

    public RobotContainer() {
        // Set up auto routines
        autoChooser = new LoggedDashboardChooser<>("Auto Choices", AutoBuilder.buildAutoChooser());

        // Characterization routines
        autoChooser.addOption("Drive 1 m/s Characterization", drive.chassisSpeeds(() -> new ChassisSpeeds(1.0, 0.0, 0.0)));
        autoChooser.addOption("Drive 2 m/s Characterization", drive.chassisSpeeds(() -> new ChassisSpeeds(2.0, 0.0, 0.0)));
        autoChooser.addOption("Drive 3 m/s Characterization", drive.chassisSpeeds(() -> new ChassisSpeeds(3.0, 0.0, 0.0)));
        autoChooser.addOption("Drive 4 m/s Characterization", drive.chassisSpeeds(() -> new ChassisSpeeds(4.0, 0.0, 0.0)));
        autoChooser.addOption("Drive Full Speed Characterization", drive.fullSpeedCharacterization());
        autoChooser.addOption("Drive Wheel Radius Characterization", drive.wheelRadiusCharacterization());
        autoChooser.addOption("Drive Slip Current Characterization", drive.slipCurrentCharacterization());
        autoChooser.addOption("Drive Module Test", drive.moduleTest());

        configureButtonBindings();
    }

    private void configureButtonBindings() {
        // Default command, normal field-relative drive
        drive.setDefaultCommand(drive.joystickDrive());

        // Lock to 0° when A button is held
        controller.a().whileTrue(drive.joystickDrive().withHeadingOverride(() -> OptionalDouble.of(0.0)));

        // Switch to X pattern while X button is held
        controller.x().whileTrue(drive.stop().withStopWithX());

        // Reset gyro to 0° when B button is pressed
        controller.b().onTrue(robotState.resetRotation());

        // Toggle arm pivot between STOW and DEPLOY when Y is pressed
        controller.y().onTrue(Commands.runOnce(() -> armPivot.setGoal(
                armPivot.getGoal() == ArmPivot.Goal.DEPLOY ? ArmPivot.Goal.STOW : ArmPivot.Goal.DEPLOY)));

        // Toggle grabber open/closed when right bumper is pressed
        controller.rightBumper().onTrue(grabber.toggle());

        // Toggle elevator between bottom and top when left bumper is pressed
        controller.leftBumper().onTrue(elevator.toggleBottomTop());
    }

    public Command getAutonomousCommand() {
        return autoChooser.get();
    }

    /** Runs when enabled in Test mode */
    public Command getTestCommand() {
        return drive.moduleTest();
    }
}
