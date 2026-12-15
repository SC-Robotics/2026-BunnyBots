package frc.robot;

import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotController;
import frc.lib.Util;
import frc.lib.network.LoggedNetworkBooleanExt;
import frc.lib.subsystem.Periodic;
import frc.robot.subsystems.drive.DriveConstants;

public class OperatorDashboard implements Periodic {
    private static final String prefix = "/OperatorDashboard/";

    // Toggles and overrides
    public final LoggedNetworkBooleanExt coastOverride = new LoggedNetworkBooleanExt(prefix + "CoastOverride", false);

    // Alerts
    private final Alert coastOverrideAlert = new Alert("Coast override is enabled.", Alert.AlertType.kWarning);
    @SuppressWarnings("FieldCanBeLocal")
    private final Alert constantSetAlert = new Alert("Constants are set.", Alert.AlertType.kInfo);
    private final Alert batteryVoltageAlert = new Alert("Battery is below 12 volts!", Alert.AlertType.kError);

    private final Debouncer lowBatteryDebouncer = new Debouncer(20.0, Debouncer.DebounceType.kRising);

    private static OperatorDashboard instance;

    public static synchronized OperatorDashboard get() {
        if (instance == null) {
            instance = new OperatorDashboard();
        }

        return instance;
    }

    private OperatorDashboard() {
        if (instance != null) {
            Util.error("Duplicate OperatorDashboard created");
        }

        if (BuildConstants.tuningMode || DriveConstants.disableDriving || DriveConstants.disableGyro) {
            constantSetAlert.set(true);
        }
    }

    @Override
    public void periodicBeforeCommands() {
        if (coastOverride.get() && DriverStation.isEnabled()) {
            // Note that there will be one cycle while enabled when coast
            // override is still enabled. Oh well.
            coastOverride.set(false);
        }

        coastOverrideAlert.set(coastOverride.get());
        batteryVoltageAlert.set(lowBatteryDebouncer.calculate(RobotController.getBatteryVoltage() <= 11.8));
    }
}
