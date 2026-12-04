package frc.robot;

import com.ctre.phoenix6.CANBus;
import org.wpilib.hardware.bus.CANPort;

public final class Ports {
    /**
     * Systemcore CAN-FD port the mechanism CAN chain (intake, feeder, shooter, hanger, SPARK MAXes,
     * REV PDH) is plugged into. The roboRIO had a single built-in bus ("rio"); Systemcore has five
     * (CAN_S0..CAN_S4).
     */
    // TODO(systemcore): confirm which physical Systemcore CAN port the mechanism chain is wired to.
    public static final CANPort kMechanismCANPort = CANPort.CAN_S0;

    /** CAN port the REV PDH is on. REV PDH is on the mechanism chain on this robot. */
    // TODO(systemcore): confirm the PDH is wired to the same Systemcore CAN port as the mechanisms.
    public static final CANPort kPdhCANPort = kMechanismCANPort;

    /** CAN port the REV SPARK MAX controllers (Floor, IntakePivot) are on. */
    public static final CANPort kSparkCANPort = kMechanismCANPort;

    /**
     * Systemcore built-in CAN for CTRE devices on the mechanism chain. Was {@code new CANBus("rio")}
     * on the roboRIO. Name kept for minimal diff.
     */
    public static final CANBus kRoboRioCANBus = new CANBus(kMechanismCANPort);

    /**
     * CANivore the swerve drive uses (TalonFX, CANcoder, Pigeon). Must match the device name in
     * Phoenix Tuner / Tuner X (often {@code "Swerve Bus"} in generated projects).
     */
    // TODO(systemcore): CANivore on Systemcore requires installing CTRE's canivore-usb IPK through
    // the Systemcore web UI (see wpilibsuite/SystemcoreTesting CTR-Phoenix.md). Alternatively, move
    // the swerve chain onto a native Systemcore CAN-FD port, e.g. new CANBus(CANPort.CAN_S1).
    public static final CANBus kCANivoreCANBus = new CANBus("Swerve Bus");

    /** Bus the shooter TalonFXs are on. Use kCANivoreCANBus if shooter is on a CANivore. */
    public static final CANBus kShooterCANBus = kRoboRioCANBus;

    // CAN IDs - Mechanisms organized from lowest to highest (50s range)
    public static final int kIntakeRollers = 50;      // Intake rollers (lowest)
    public static final int kIntakePivot = 51;
    public static final int kFloor = 52;              // Floor mechanism
    public static final int kFeeder = 53;              // Feeder
    public static final int kShooterLeft = 54;
    public static final int kShooterMiddle = 55;
    public static final int kShooterRight = 56;
    public static final int kHanger = 57;               // Hanger (highest)

    // PWM Ports
    // TODO(systemcore): Systemcore has 6 SmartIO ports (0-5) instead of 10 PWM headers. Channels 3
    // and 4 are valid SmartIO numbers, but the hood servo cables must be physically moved from the
    // roboRIO PWM header to SmartIO 3/4 (or update these numbers to wherever they are plugged in).
    public static final int kHoodLeftServo = 3;
    public static final int kHoodRightServo = 4;
}
