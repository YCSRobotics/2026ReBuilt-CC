package frc.robot.subsystems;

import static org.wpilib.units.Units.Millimeters;
import static org.wpilib.units.Units.Second;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Value;

import org.wpilib.math.util.MathUtil;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearVelocity;
import org.wpilib.units.measure.Time;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.hardware.discrete.PWM;
import org.wpilib.system.Timer;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SubsystemBase;
import frc.robot.Ports;

public class Hood extends SubsystemBase {
    private static final Distance kServoLength = Millimeters.of(100);
    private static final LinearVelocity kMaxServoSpeed = Millimeters.of(20).per(Second);
    private static final double kDefaultPosition = 0.5;
    private static final double kMinPosition = 0.01;
    private static final double kMaxPosition = 0.77;
    private static final double kPositionTolerance = 0.01;

    // 2027: the Servo class was removed from WPILib. Drive the linear servos as raw PWM with the
    // same pulse range the old Servo bounds used (setBoundsMicroseconds(2000, 1800, 1500, 1200, 1000)
    // => 0.0 maps to 1000us, 1.0 maps to 2000us) and the same 20ms frame period.
    private static final int kServoMinPulseUs = 1000;
    private static final int kServoMaxPulseUs = 2000;
    private static final int kServoOutputPeriodMs = 20;

    // TODO(systemcore): these are SmartIO channels on Systemcore; see Ports.kHoodLeftServo/kHoodRightServo.
    private final PWM leftServo;
    private final PWM rightServo;
    // 2027: Shuffleboard was removed; "Hood/Position" is now a Tunable (editable from the dashboard).
    private final TunableDouble positionEntry = Tunables.addDouble("Hood/Position", kDefaultPosition);

    private double currentPosition = 0.5;
    private double targetPosition = 0.5;
    private Time lastUpdateTime = Seconds.of(0);

    public Hood() {
        leftServo = new PWM(Ports.kHoodLeftServo);
        rightServo = new PWM(Ports.kHoodRightServo);
        leftServo.setOutputPeriod(kServoOutputPeriodMs);
        rightServo.setOutputPeriod(kServoOutputPeriodMs);
        setPosition(currentPosition);
    }

    /** Expects a position between 0.0 and 1.0 */
    public void setPosition(double position) {
        final double clampedPosition = Math.clamp(position, kMinPosition, kMaxPosition);
        final int pulseUs = positionToPulseMicroseconds(clampedPosition);
        leftServo.setPulseTimeMicroseconds(pulseUs);
        rightServo.setPulseTimeMicroseconds(pulseUs);
        targetPosition = clampedPosition;
    }

    /** Maps a 0.0-1.0 servo position to a pulse width, matching the 2026 Servo.set() behavior. */
    private static int positionToPulseMicroseconds(double position) {
        return (int) Math.round(kServoMinPulseUs + position * (kServoMaxPulseUs - kServoMinPulseUs));
    }

    /** Expects a position between 0.0 and 1.0 */
    public Command positionCommand(double position) {
        return runOnce(() -> setPosition(position))
            .andThen(Commands.waitUntil(this::isPositionWithinTolerance));
    }

    public boolean isPositionWithinTolerance() {
        return MathUtil.isNear(targetPosition, currentPosition, kPositionTolerance);
    }

    private void updateCurrentPosition() {
        final Time currentTime = Seconds.of(Timer.getTimestamp());
        final Time elapsedTime = currentTime.minus(lastUpdateTime);
        lastUpdateTime = currentTime;

        if (isPositionWithinTolerance()) {
            currentPosition = targetPosition;
            return;
        }

        final Distance maxDistanceTraveled = kMaxServoSpeed.times(elapsedTime);
        final double maxPercentageTraveled = maxDistanceTraveled.div(kServoLength).in(Value);
        currentPosition = targetPosition > currentPosition
            ? Math.min(targetPosition, currentPosition + maxPercentageTraveled)
            : Math.max(targetPosition, currentPosition - maxPercentageTraveled);
    }

    @Override
    public void periodic() {
        final double dashboardPosition = positionEntry.get();
        if (getCurrentCommand() == null) {
            setPosition(dashboardPosition);
        }
        updateCurrentPosition();
    }

    @Override
    public void logTo(TelemetryTable table) {
        // 2027: Sendable/SendableBuilder were replaced by the Telemetry API.
        super.logTo(table);
        table.log("Command", getCurrentCommand() != null ? getCurrentCommand().getName() : "null");
        table.log("Current Position", currentPosition);
        table.log("Target Position", targetPosition); // 2027: Sendable setter removed (was value -> setPosition(value)); tune via Tunables instead
    }
}
