package frc.robot;

import com.ctre.phoenix6.CANBus;

public final class Constants {
    public static final double loopPeriod = 0.02;

    // This robot has no CANivore, so the "canivore" bus is the roboRIO bus.
    // frc.lib uses this name, so keep it. Change to new CANBus("*") if a CANivore is added.
    public static final CANBus canivoreBus = CANBus.roboRIO();
    public static final boolean isCANFD = false;

    public static final class Simulation {
        /**
         * If true, replay will run as fast as your computer can go and log to a log file instead of
         * NetworkTables. You will have to open the log file to see anything.
         */
        public static final boolean replayRunAsFastAsPossible = true;
    }
}
