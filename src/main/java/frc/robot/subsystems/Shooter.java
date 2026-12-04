package frc.robot.subsystems;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.Volts;

import java.util.List;

import com.ctre.phoenix6.configs.ClosedLoopRampsConfigs;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.configs.VoltageConfigs;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SubsystemBase;
import frc.robot.Constants;
import frc.robot.Constants.KrakenX60;
import frc.robot.Ports;

/**
 * Shooter subsystem (3 Kraken X60). Velocity closed-loop for spool; coast on stop.
 */
public class Shooter extends SubsystemBase {
    private static final double kDefaultTargetRPM = 3000.0;
    private static final double kClosedLoopRampSeconds = 0.25;
    private static final AngularVelocity kVelocityTolerance = RPM.of(100);

    private final TalonFX leftMotor, middleMotor, rightMotor;
    private final List<TalonFX> motors;
    private final VelocityVoltage velocityRequest = new VelocityVoltage(0).withSlot(0);
    private final VoltageOut voltageRequest = new VoltageOut(0);

    // 2027: Shuffleboard was removed; "Shooter/Target RPM" is now a Tunable (editable from the dashboard).
    private final TunableDouble targetRpmEntry = Tunables.addDouble("Shooter/Target RPM", kDefaultTargetRPM);
    private double dashboardTargetRPM = kDefaultTargetRPM;
    /** Actual RPM setpoint sent to motors (for NT/Advantage Scope). */
    private double currentTargetRPM = kDefaultTargetRPM;

    public Shooter() {
        if (Constants.MechanismPresence.kShooter()) {
            leftMotor = new TalonFX(Ports.kShooterLeft, Ports.kShooterCANBus);
            middleMotor = new TalonFX(Ports.kShooterMiddle, Ports.kShooterCANBus);
            rightMotor = new TalonFX(Ports.kShooterRight, Ports.kShooterCANBus);
            motors = List.of(leftMotor, middleMotor, rightMotor);
            configureMotor(leftMotor, InvertedValue.CounterClockwise_Positive);
            configureMotor(middleMotor, InvertedValue.CounterClockwise_Positive);
            configureMotor(rightMotor, InvertedValue.Clockwise_Positive);
        } else {
            leftMotor = null;
            middleMotor = null;
            rightMotor = null;
            motors = List.of();
        }
    }

    @Override
    public void periodic() {
        dashboardTargetRPM = targetRpmEntry.get();
    }

    private void configureMotor(TalonFX motor, InvertedValue invertDirection) {
        final TalonFXConfiguration config = new TalonFXConfiguration()
            .withMotorOutput(
                new MotorOutputConfigs()
                    .withInverted(invertDirection)
                    .withNeutralMode(NeutralModeValue.Coast)
            )
            .withVoltage(
                new VoltageConfigs()
                    .withPeakReverseVoltage(Volts.of(0))
            )
            .withCurrentLimits(
                new CurrentLimitsConfigs()
                    .withStatorCurrentLimit(Amps.of(120))
                    .withStatorCurrentLimitEnable(true)
                    .withSupplyCurrentLimit(Amps.of(70))
                    .withSupplyCurrentLimitEnable(true)
            )
            .withClosedLoopRamps(
                new ClosedLoopRampsConfigs()
                    .withVoltageClosedLoopRampPeriod(kClosedLoopRampSeconds)
            )
            .withSlot0(
                new Slot0Configs()
                    .withKP(0.5)
                    .withKI(2)
                    .withKD(0)
                    .withKV(12.0 / KrakenX60.kFreeSpeed.in(RotationsPerSecond))
            );
        
        motor.getConfigurator().apply(config);
    }

    public void setRPM(double rpm) {
        currentTargetRPM = rpm;
        for (final TalonFX m : motors) {
            m.setControl(velocityRequest.withVelocity(RPM.of(rpm)));
        }
    }

    public void setPercentOutput(double percentOutput) {
        for (final TalonFX m : motors) {
            m.setControl(voltageRequest.withOutput(Volts.of(percentOutput * 12.0)));
        }
    }

    public void stop() {
        setPercentOutput(0.0);
    }

    public Command spinUpCommand(double rpm) {
        return runOnce(() -> setRPM(rpm))
            .andThen(Commands.waitUntil(this::isVelocityWithinTolerance));
    }

    public Command dashboardSpinUpCommand() {
        return defer(() -> spinUpCommand(dashboardTargetRPM)); 
    }

    public double getDashboardTargetRPM() {
        return dashboardTargetRPM;
    }

    public boolean isVelocityWithinTolerance() {
        if (motors.isEmpty()) return true;
        return motors.stream().allMatch(m -> {
            final boolean isInVelocityMode = m.getAppliedControl().equals(velocityRequest);
            final AngularVelocity currentVelocity = m.getVelocity().getValue();
            final AngularVelocity targetVelocity = velocityRequest.getVelocityMeasure();
            return isInVelocityMode && currentVelocity.isNear(targetVelocity, kVelocityTolerance);
        });
    }

    private void logMotorTo(TelemetryTable table, TalonFX motor, String name) {
        table.log(name + " RPM", motor.getVelocity().getValue().in(RPM));
        table.log(name + " Stator Current", motor.getStatorCurrent().getValue().in(Amps));
        table.log(name + " Supply Current", motor.getSupplyCurrent().getValue().in(Amps));
    }

    @Override
    public void logTo(TelemetryTable table) {
        // 2027: Sendable/SendableBuilder were replaced by the Telemetry API.
        super.logTo(table);
        table.log("Command", getCurrentCommand() != null ? getCurrentCommand().getName() : "null");
        table.log("Present", !motors.isEmpty());
        if (leftMotor != null) logMotorTo(table, leftMotor, "Left");
        if (middleMotor != null) logMotorTo(table, middleMotor, "Middle");
        if (rightMotor != null) logMotorTo(table, rightMotor, "Right");
        table.log("Target RPM", currentTargetRPM);
    }
}
