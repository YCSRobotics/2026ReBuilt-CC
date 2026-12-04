// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.google.gson.JsonArray;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.system.Filesystem;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.CommandXboxController;
import org.wpilib.command2.button.RobotModeTriggers;
import org.wpilib.command2.button.Trigger;
import org.wpilib.system.DataLogManager;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.XboxController;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.power.PowerDistribution;
import org.wpilib.system.RobotController;
import org.wpilib.system.Timer;
import org.wpilib.datalog.DoubleLogEntry;
import org.wpilib.telemetry.Telemetry;
import frc.robot.commands.AutoRoutines;
import frc.robot.commands.ManualDriveCommand;
import frc.robot.commands.PrepareShotCommand;
import frc.robot.commands.SubsystemCommands;
import frc.robot.Landmarks;
import frc.robot.subsystems.Feeder;
import frc.robot.subsystems.Floor;
// import frc.robot.subsystems.Hanger;
import frc.robot.subsystems.Hood;
import frc.robot.subsystems.Hanger;
import frc.robot.subsystems.IntakePivot;
import frc.robot.subsystems.IntakeRollers;
import frc.robot.subsystems.Limelight;
import frc.robot.subsystems.Shooter;
import frc.robot.subsystems.Swerve;
import frc.util.SwerveTelemetry;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */
public class RobotContainer {
    private static final double kStartPoseReadyTranslationToleranceMeters = 0.10;
    private static final double kStartPoseReadyHeadingToleranceDegrees = 3.0;

    private static final double kBackupPosePublishPeriodSeconds = 1.0;

    private final PowerDistribution pdh = new PowerDistribution(Ports.kPdhCANPort, 5, PowerDistribution.ModuleType.REV);
    private final DoubleLogEntry pdhVoltageLog;
    private final DoubleLogEntry pdhTotalCurrentLog;
    private final DoubleLogEntry batteryVoltageLog;
    private final Swerve swerve = new Swerve();
    private final IntakePivot intakePivot = new IntakePivot();
    private final IntakeRollers intakeRollers = new IntakeRollers();
    private final Floor floor = new Floor();
    private final Feeder feeder = new Feeder();
    private final Shooter shooter = new Shooter();
    private final Hood hood = new Hood();
    private final Hanger hanger = new Hanger();
    private final Limelight limelight = new Limelight("limelight");

    private final SwerveTelemetry swerveTelemetry = new SwerveTelemetry();
    private double lastBackupPosePublishSeconds = Double.NEGATIVE_INFINITY;
    
    private final CommandXboxController driver = new CommandXboxController(0);
    private final CommandXboxController operator = new CommandXboxController(1);
    private final Pose2d backupAndShootExpectedStartPose = loadExpectedStartPoseFromTrajectory("BackupShoot")
        .orElse(new Pose2d());

    private final AutoRoutines autoRoutines = new AutoRoutines(swerve, intakePivot, intakeRollers, floor, feeder, shooter, hood, hanger, limelight);
    private final SubsystemCommands subsystemCommands = new SubsystemCommands(
        swerve, intakePivot, floor, feeder, shooter, hood, hanger,
        () -> -driver.getLeftY(),
        () -> -driver.getLeftX()
    );
    
    /** The container for the robot. Contains subsystems, OI devices, and commands. */
    public RobotContainer() {
        final var log = DataLogManager.getLog();
        pdhVoltageLog = new DoubleLogEntry(log, "/PDH/Voltage");
        pdhTotalCurrentLog = new DoubleLogEntry(log, "/PDH/TotalCurrent");
        batteryVoltageLog = new DoubleLogEntry(log, "/Robot/BatteryVoltage");

        pdh.setSwitchableChannel(true);
        configureBindings();
        autoRoutines.configure();
        swerve.registerTelemetry(swerveTelemetry::telemeterize);
    }

    /**
     * Writes pack voltage and PDH total current to wpilog only (not SmartDashboard).
     * REV PDH {@link PowerDistribution#getTotalCurrent()} is unsupported and returns 0;
     * sum the cached per-channel currents instead. One extra JNI fill of 24 channels per
     * 20 ms cycle — still cheaper than NT publish.
     */
    public void logPower() {
        batteryVoltageLog.append(RobotController.getBatteryVoltage());
        pdhVoltageLog.append(pdh.getVoltage());
        pdhTotalCurrentLog.append(sumPdhChannelCurrents());
    }

    private double sumPdhChannelCurrents() {
        double total = 0.0;
        for (final double channelAmps : pdh.getAllCurrents()) {
            total += channelAmps;
        }
        return total;
    }

    /**
     * Use this method to define your trigger->command mappings. Triggers can be created via the
     * {@link Trigger#Trigger(java.util.function.BooleanSupplier)} constructor with an arbitrary
     * predicate, or via the named factories in {@link
     * org.wpilib.command2.button.CommandGenericHID}'s subclasses for {@link
     * CommandXboxController Xbox}/{@link org.wpilib.command2.button.CommandPS4Controller
     * PS4} controllers or {@link org.wpilib.command2.button.CommandJoystick Flight
     * joysticks}.
     */
    private void configureBindings() {
        configureManualDriveBindings();
        limelight.setDefaultCommand(updateVisionCommand());

        // On teleop start: if vision never found 2 AprilTags, reset to the hub-front position for the
        // current alliance. Derived from Landmarks hub coordinates + 41" offset — stays correct if
        // field measurements change. Handles the "nothing auto" strategy where the robot sits at the
        // hub and the camera cannot see tags at close range (too close for a valid pose solve).
        RobotModeTriggers.teleop().onTrue(Commands.runOnce(() -> {
            if (!limelight.hasInitializedPose()) {
                swerve.resetPoseAndGyro(Landmarks.practiceInitialPose());
            }
        }));

        // On enable: home intake pivot (if present) then hanger.
        final Command onEnableCommand = Commands.waitSeconds(0.3).andThen(
            Constants.MechanismPresence.kIntakePivot()
                ? intakePivot.homingCommand().andThen(hanger.homingCommand())
                : hanger.homingCommand());
        RobotModeTriggers.autonomous().or(RobotModeTriggers.teleop()).onTrue(onEnableCommand);

        // Operator: aim-only (left trigger), aim-and-shoot (right trigger), manual shoot (right bumper, dashboard RPM),
        // and manual shoot presets (Y / X / A / B = table rows).
        operator.leftTrigger(0.2).whileTrue(Commands.deferredProxy(() -> subsystemCommands.aimOnly()));
        operator.rightTrigger().whileTrue(subsystemCommands.aimAndShoot());
        operator.rightBumper().whileTrue(subsystemCommands.shootManually());
        operator.y().whileTrue(subsystemCommands.shootWithPreset(
            PrepareShotCommand.Y_KEY_SHOT.shooterRPM,
            PrepareShotCommand.Y_KEY_SHOT.hoodPosition));
        operator.x().whileTrue(subsystemCommands.shootWithPreset(
            PrepareShotCommand.X_KEY_SHOT.shooterRPM,
            PrepareShotCommand.X_KEY_SHOT.hoodPosition));
        operator.b().whileTrue(subsystemCommands.shootWithPreset(
            PrepareShotCommand.B_KEY_SHOT.shooterRPM,
            PrepareShotCommand.B_KEY_SHOT.hoodPosition));
        operator.a().whileTrue(subsystemCommands.shootWithPreset(
            PrepareShotCommand.A_KEY_SHOT.shooterRPM,
            PrepareShotCommand.A_KEY_SHOT.hoodPosition));
        operator.dpadUp().onTrue(hanger.positionCommand(Hanger.Position.HANGING));
        operator.dpadDown().onTrue(hanger.positionCommand(Hanger.Position.HUNG));
        // Driver: intake only (pivot + rollers on left trigger, stow on left bumper).
        if (Constants.MechanismPresence.kIntakePivot()) {
            driver.leftTrigger().debounce(0.15).whileTrue(
                Commands.startEnd(
                    () -> {
                        intakePivot.set(IntakePivot.Position.INTAKE);
                        intakeRollers.set(IntakeRollers.Speed.INTAKE);
                    },
                    () -> {
                        intakePivot.set(IntakePivot.Position.STOWED);
                        intakeRollers.set(IntakeRollers.Speed.STOP);
                    },
                    intakePivot, intakeRollers));
            driver.leftBumper().onTrue(intakePivot.runOnce(() -> intakePivot.set(IntakePivot.Position.STOWED)));
        }
    }

    private void configureManualDriveBindings() {
        final ManualDriveCommand manualDriveCommand = new ManualDriveCommand(
            swerve, 
            () -> -driver.getLeftY(), 
            () -> -driver.getLeftX(), 
            () -> -driver.getRightX()
        );
        swerve.setDefaultCommand(manualDriveCommand);
        // Back/Start: read the DS HID bitmask. XboxController.getRawButton() warns and returns
        // false when stick buttonCount is reported as 6 even though DS lights button 7/8.
        // Back on this pad latches in the bitmask (press = bit on, next press = bit off), so
        // onTrue never sees a second rising edge. onChange toggles on both edges.
        dsHidButton(driver.getHID().getHID().getPort(), XboxController.Button.VIEW)
            .onChange(Commands.runOnce(manualDriveCommand::toggleFieldCentric));

        // Start = full reset (origin, 0°). Y = set heading to alliance forward (keep position); use when facing opposing wall.
        dsHidButton(driver.getHID().getHID().getPort(), XboxController.Button.MENU)
            .onTrue(Commands.runOnce(() -> swerve.resetPoseAndGyro(new Pose2d())));
        driver.y().onTrue(Commands.runOnce(() -> swerve.resetHeadingToAllianceForward()));

        // Practice-only: disabled operator action to set a deterministic starting pose.
        // Driver A (while disabled) sets pose to the known Red-hub practice placement.
        RobotModeTriggers.disabled()
            .and(driver.a())
            .onTrue(
                Commands.runOnce(() -> {
                    if (!RobotState.isFMSAttached()) {
                        swerve.resetPoseAndGyro(Landmarks.practiceRedHubPose());
                        // Keep field-centric reference aligned with the fixed red-hub practice pose.
                        swerve.setOperatorPerspectiveForPracticeRed();
                    }
                }).ignoringDisable(true)
            );
    }

    /**
     * 2027: DS button indices are 0-indexed (SDL gamepad layout); Back is now VIEW and Start is MENU.
     * DriverStation.getStickButtons moved to DriverStationBackend and returns a long bitmask.
     * TODO(systemcore): re-verify on the FIRST Driver Station 7 that the Back/View "latching" quirk
     * this workaround was written for still happens; if not, driver.view()/driver.menu() can replace it. Uses the joystick bitmask so presses still register
     * when {@code getStickButtonCount} is stale or low (WPILib {@code getRawButton} then
     * warns and returns false).
     */
    private static Trigger dsHidButton(int port, XboxController.Button button) {
        final long mask = 1L << button.value;
        return new Trigger(() -> (DriverStationBackend.getStickButtons(port) & mask) != 0);
    }

    /**
     * Competition sequence for feeder + shooter only: spin up shooter to dashboard RPM,
     * wait until at speed, then run feeder for {@link Constants.ShooterFeeder#kFeedDurationSeconds}.
     * Use when Hood/Floor/Intake are not in the loop.
     */
    private Command shootSequenceCommand() {
        Command cmd = shooter.spinUpCommand(shooter.getDashboardTargetRPM())
            .andThen(feeder.feedCommand().withTimeout(Constants.ShooterFeeder.kFeedDurationSeconds))
            .finallyDo(() -> shooter.stop());
        cmd.addRequirements(shooter, feeder);
        return cmd;
    }

    private Command updateVisionCommand() {
        return limelight.visionUpdateCommand(swerve);
    }

    private java.util.Optional<Pose2d> loadExpectedStartPoseFromTrajectory(String trajectoryName) {
        final Path trajPath = Filesystem.getDeployDirectory()
            .toPath()
            .resolve("choreo")
            .resolve(trajectoryName + ".traj");
        try {
            final String json = Files.readString(trajPath);
            final JsonObject root = JsonParser.parseString(json).getAsJsonObject();
            final JsonArray waypoints = root.getAsJsonObject("snapshot").getAsJsonArray("waypoints");
            if (waypoints == null || waypoints.isEmpty()) {
                return java.util.Optional.empty();
            }
            final JsonObject first = waypoints.get(0).getAsJsonObject();
            final double x = first.get("x").getAsDouble();
            final double y = first.get("y").getAsDouble();
            final double headingRad = first.get("heading").getAsDouble();
            return java.util.Optional.of(new Pose2d(x, y, Rotation2d.fromRadians(headingRad)));
        } catch (IOException | IllegalStateException | UnsupportedOperationException ex) {
            Telemetry.log("Auto/BackupAndShoot/ExpectedStart/LoadError", ex.getMessage());
            return java.util.Optional.empty();
        }
    }

    /**
     * Publishes Backup-and-Shoot start-pose error while disabled, at 1 Hz.
     * Pose reset logic is unchanged; this is lining-up telemetry only.
     */
    public void publishBackupStartPoseDiagnostics() {
        final double now = Timer.getTimestamp();
        if (now - lastBackupPosePublishSeconds < kBackupPosePublishPeriodSeconds) {
            return;
        }
        lastBackupPosePublishSeconds = now;
        final Pose2d currentPose = swerve.getState().Pose;
        final double expectedX = backupAndShootExpectedStartPose.getX();
        final double expectedY = backupAndShootExpectedStartPose.getY();
        final double expectedHeadingDeg = backupAndShootExpectedStartPose.getRotation().getDegrees();

        final double errorX = currentPose.getX() - expectedX;
        final double errorY = currentPose.getY() - expectedY;
        final double translationError = Math.hypot(errorX, errorY);
        final double headingErrorDeg = currentPose.getRotation()
            .minus(backupAndShootExpectedStartPose.getRotation())
            .getDegrees();
        final double absHeadingErrorDeg = Math.abs(headingErrorDeg);

        Telemetry.log("Auto/BackupAndShoot/ExpectedStart/X (m)", expectedX);
        Telemetry.log("Auto/BackupAndShoot/ExpectedStart/Y (m)", expectedY);
        Telemetry.log("Auto/BackupAndShoot/ExpectedStart/Heading (deg)", expectedHeadingDeg);
        Telemetry.log("Auto/BackupAndShoot/StartError/X (m)", errorX);
        Telemetry.log("Auto/BackupAndShoot/StartError/Y (m)", errorY);
        Telemetry.log("Auto/BackupAndShoot/StartError/Translation (m)", translationError);
        Telemetry.log("Auto/BackupAndShoot/StartError/Heading (deg)", headingErrorDeg);
        Telemetry.log(
            "Auto/BackupAndShoot/StartPoseReady",
            translationError <= kStartPoseReadyTranslationToleranceMeters
                && absHeadingErrorDeg <= kStartPoseReadyHeadingToleranceDegrees
        );
    }
}
