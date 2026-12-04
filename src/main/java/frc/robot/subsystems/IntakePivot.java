package frc.robot.subsystems;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.RPM;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.config.SparkMaxConfig;

import java.util.concurrent.atomic.AtomicReference;

import org.wpilib.math.filter.Debouncer;
import org.wpilib.units.measure.Angle;
import org.wpilib.datalog.DoubleLogEntry;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.system.DataLogManager;
import org.wpilib.command2.Command;
import org.wpilib.command2.Command.InterruptionBehavior;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SubsystemBase;
import frc.robot.Constants;
import frc.robot.Constants.Neo2;
import frc.robot.Ports;

/**
 * Intake pivot: Neo 2.0 on SPARK Max with REV MAXMotion position control.
 */
public class IntakePivot extends SubsystemBase {
    public enum Position {
        HOMED(110),
        STOWED(100),
        /** Setpoint in degrees (intake = down). */
        INTAKE(-4),
        AGITATE(20);

        private final double degrees;

        private Position(double degrees) {
            this.degrees = degrees;
        }

        public Angle angle() {
            return Degrees.of(degrees);
        }
    }

    private static final double kPivotReduction = 50.0;
    /**
     * 2027 REVLib removed SPARK encoder conversion factors: positions are now reported in motor
     * rotations. This subsystem keeps working in mechanism degrees and converts at the SPARK boundary.
     * 1 motor rotation = 360 / 50 = 7.2 mechanism degrees.
     */
    private static final double kDegreesPerMotorRotation = 360.0 / kPivotReduction;
    private static final Angle kPositionTolerance = Degrees.of(5);

    /** MAXMotion feeds profile setpoints (small per-step error); need high P so ~0.5° error still gives ≥5% (0.1*0.5=0.05). */
    private static final double kP = 0.1;
    // 2027: closed-loop error is now in motor rotations instead of mechanism degrees, so P and D are
    // scaled by degrees-per-rotation to keep the same output for the same physical error.
    // TODO(systemcore): re-verify pivot tuning on the robot after the REVLib 2027 unit change.
    private static final double kPRotations = kP * kDegreesPerMotorRotation;
    private static final double kI = 0;
    /** Dampens oscillation when holding position after homing (no trigger pressed). */
    private static final double kD = 1e-4;
    private static final double kDRotations = kD * kDegreesPerMotorRotation;
    private static final double kIz = 0;
    /** Clamp 85%: allows faster tracking of profile. */
    private static final double kMaxOutput = 0.85;
    private static final double kMinOutput = -0.85;
    /** Neo cannot exceed free speed; no point requesting higher cruise RPM. */
    private static final double kCruiseVelRPM = Neo2.kFreeSpeed.in(RPM);
    /** Base MAXMotion accel (motor RPM/s); multiply for snappier ramps (current limit still applies). */
    private static final double kMaxAccelRPMPerSecBase = 2000.0;
    private static final double kAccelMultiplier = 2.5;
    private static final double kMaxAccelRPMPerSec = kMaxAccelRPMPerSecBase * kAccelMultiplier;
    /**
     * Fraction of full-scale kV (12 V at Neo free speed). Higher = stronger velocity feedforward.
     * Tune if oscillation increases (lower) or motion feels soft (raise).
     */
    private static final double kKvFraction = 0.55;
    /** Looser tolerance so profile doesn't over-correct and cause back-and-forth oscillation. */
    private static final double kAllowedErrDegrees = 8;
    private static final int kSmartCurrentLimitAmps = 40;
    /** false = motor positive lowers pivot (encoder decreases toward INTAKE). Reversed so homing drives toward 110° stop. */
    private static final boolean kPivotMotorInverted = false;
    /** Lower value = slower homing so you can stop if pivot moves wrong way. */
    private static final double kHomingPercentOutput = 0.05;
    /** true = drive toward 110° stop with +output. With motor inverted=false, positive output raises pivot to stop. */
    private static final boolean kHomingPositiveTowardStop = true;
    /** Current (A) above which we consider the pivot at the hard stop. */
    private static final double kHomingCurrentThresholdAmps = 6;
    /** Require current > threshold for this long (s) before declaring at stop, to avoid false triggers. */
    private static final double kHomingCurrentDebounceSeconds = 0.1;
    /** Safety: cancel homing if we don't hit the stop within this time (s). */
    private static final double kHomingTimeoutSeconds = 3.0;

    private final SparkMax motor;
    private final SparkClosedLoopController closedLoop;
    private final RelativeEncoder encoder;
    private double targetPositionDegrees;

    private final DoubleLogEntry angleDegLog;
    private final DoubleLogEntry velocityRpmLog;
    private final DoubleLogEntry currentAmpLog;
    /** Logged for AdvantageScope: 0=idle, 1=homing, 2=stowed, 3=intake, 4=agitate. */
    private final DoubleLogEntry stateLog;
    private final DoubleLogEntry targetDegLog;
    private final DoubleLogEntry appliedOutputLog;
    /** 0=idle, 1=homing, 2=stowed, 3=intake, 4=agitate. Set by set() and homing. */
    private volatile int pivotLogState = 0;

    private boolean isHomed = false;

    public IntakePivot() {
        if (Constants.MechanismPresence.kIntakePivot()) {
            motor = new SparkMax(Ports.kSparkCANPort, Ports.kIntakePivot, SparkLowLevel.MotorType.kBrushless);
            final SparkMaxConfig config = new SparkMaxConfig();
            config.idleMode(SparkBaseConfig.IdleMode.kBrake);
            config.inverted(kPivotMotorInverted);
            config.smartCurrentLimit(kSmartCurrentLimitAmps);
            config.closedLoop
                .p(kPRotations)
                .i(kI)
                .d(kDRotations)
                .iZone(kIz)
                .outputRange(kMinOutput, kMaxOutput);
            // REV kV is Volts per RPM.
            config.closedLoop.feedForward.kV(kKvFraction * 12.0 / Neo2.kFreeSpeed.in(RPM));
            config.closedLoop.maxMotion
                .cruiseVelocity(kCruiseVelRPM)        // Motor RPM
                .maxAcceleration(kMaxAccelRPMPerSec) // Motor RPM per second
                .allowedProfileError(kAllowedErrDegrees / kDegreesPerMotorRotation); // Motor rotations (2027: no conversion factor)
            // Velocity kept in motor RPM (not mechanism RPM); MAXMotion cruise/accel are motor RPM to match.
            // 2027 REVLib: positionConversionFactor/velocityConversionFactor were removed. Encoder position
            // is motor rotations (converted with kDegreesPerMotorRotation) and velocity is motor RPM,
            // which is what the old 1.0 velocity factor produced.
            // Persist so motor inversion is stored on SPARK Max (applies to percent output during homing).
            motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
            closedLoop = motor.getClosedLoopController();
            encoder = motor.getEncoder();
            targetPositionDegrees = Position.STOWED.angle().in(Degrees);
        } else {
            motor = null;
            closedLoop = null;
            encoder = null;
            targetPositionDegrees = Position.STOWED.angle().in(Degrees);
        }

        angleDegLog = new DoubleLogEntry(DataLogManager.getLog(), "/intake/pivot/angle_deg");
        velocityRpmLog = new DoubleLogEntry(DataLogManager.getLog(), "/intake/pivot/velocity_rpm");
        currentAmpLog = new DoubleLogEntry(DataLogManager.getLog(), "/intake/pivot/current_amp");
        stateLog = new DoubleLogEntry(DataLogManager.getLog(), "/intake/pivot/state");
        targetDegLog = new DoubleLogEntry(DataLogManager.getLog(), "/intake/pivot/target_deg");
        appliedOutputLog = new DoubleLogEntry(DataLogManager.getLog(), "/intake/pivot/applied_output");
    }

    /** For use by agitate and other commands that need to wait for position. */
    public boolean isPositionWithinTolerance() {
        if (encoder == null) return true;
        double currentDegrees = getPositionDegrees();
        return Math.abs(currentDegrees - targetPositionDegrees) <= kPositionTolerance.in(Degrees);
    }

    /** Pivot angle in mechanism degrees (encoder reports motor rotations in 2027 REVLib). */
    private double getPositionDegrees() {
        return encoder.getPosition().get() * kDegreesPerMotorRotation;
    }

    private void setPercentOutput(double percentOutput) {
        if (motor != null) motor.setThrottle(percentOutput); // 2027 REVLib: set() -> setThrottle()
    }

    /** Stops pivot immediately (0% output). Use on trigger release so motion stops before applying STOWED setpoint. */
    public void stopMoving() {
        setPercentOutput(0);
    }

    public void set(Position position) {
        targetPositionDegrees = position.angle().in(Degrees);
        pivotLogState = position == Position.STOWED || position == Position.HOMED ? 2
            : position == Position.INTAKE ? 3
            : 4; // AGITATE
        if (closedLoop != null) {
            closedLoop.setSetpoint(targetPositionDegrees / kDegreesPerMotorRotation, SparkBase.ControlType.kMAXMotionPositionControl);
        }
    }

    /**
     * Home by driving in one fixed direction toward the 110° hard stop until current is sustained above threshold, then set encoder to 110° and command STOWED.
     * We do not use encoder position to choose direction: at startup the encoder is unreliable (often 0). The mechanism cannot be past 110° (stop), so one direction always reaches the stop.
     * Debouncer avoids false triggers from brief current spikes.
     */
    public Command homingCommand() {
        if (motor == null || encoder == null) return Commands.none();
        final double homingOutput = kHomingPositiveTowardStop ? kHomingPercentOutput : -kHomingPercentOutput;
        final AtomicReference<Debouncer> atStopDebouncerRef = new AtomicReference<>();
        return Commands.sequence(
            Commands.runOnce(() -> {
                atStopDebouncerRef.set(new Debouncer(kHomingCurrentDebounceSeconds)); // fresh debouncer per run
                pivotLogState = 1; // homing
                targetPositionDegrees = Position.HOMED.angle().in(Degrees); // for logging: target shows 110° during homing
                setPercentOutput(homingOutput);
            }),
            Commands.waitUntil(() -> atStopDebouncerRef.get().calculate(motor.getOutputCurrent().get() > kHomingCurrentThresholdAmps)),
            Commands.runOnce(() -> {
                stopMoving();
                encoder.setPosition(Position.HOMED.angle().in(Degrees) / kDegreesPerMotorRotation);
                isHomed = true;
                set(Position.STOWED);
            })
        )
        .finallyDo(() -> stopMoving()) // stop motor on success, timeout, or interrupt
        .withTimeout(kHomingTimeoutSeconds)
        .unless(() -> isHomed)
        .withInterruptBehavior(InterruptionBehavior.CANCEL_INCOMING);
    }

    @Override
    public void periodic() {
        if (motor != null && encoder != null) {
            angleDegLog.append(getPositionDegrees());
            velocityRpmLog.append(encoder.getVelocity().get());
            currentAmpLog.append(motor.getOutputCurrent().get());
            stateLog.append(pivotLogState);
            targetDegLog.append(targetPositionDegrees);
            appliedOutputLog.append(motor.getAppliedOutput().get());
        }
    }

    @Override
    public void logTo(TelemetryTable table) {
        // 2027: Sendable/SendableBuilder were replaced by the Telemetry API.
        super.logTo(table);
        table.log("Command", getCurrentCommand() != null ? getCurrentCommand().getName() : "null");
        table.log("Present", motor != null);
        table.log("Target (deg)", targetPositionDegrees);
        table.log("State", (double) pivotLogState); // 0=idle, 1=homing, 2=stowed, 3=intake, 4=agitate
        if (motor != null && encoder != null) {
            table.log("Angle (deg)", getPositionDegrees());
            table.log("Velocity (RPM)", encoder.getVelocity().get());
            table.log("Pivot Supply Current", motor.getOutputCurrent().get());
            table.log("Applied Output", motor.getAppliedOutput().get());
        }
    }
}
