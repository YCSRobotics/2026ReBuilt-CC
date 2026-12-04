// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static org.wpilib.units.Units.Volts;

import com.ctre.phoenix6.SignalLogger;
import org.wpilib.system.DataLogManager;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.system.RobotController;
import org.wpilib.framework.TimedRobot;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.command2.CommandScheduler;
import frc.robot.LimelightHelpers;

/**
 * The methods in this class are called automatically corresponding to each mode, as described in
 * the TimedRobot documentation. If you change the name of this class or the package after creating
 * this project, you must also update the Main.java file in the project.
 */
public class Robot extends TimedRobot {
    private final RobotContainer m_robotContainer;
    
    /**
     * This function is run when the robot is first started up and should be used for any
     * initialization code.
     */
    public Robot() {
        // Internal flash only. Do not probe /u or /media/sda1: a failed USB port or
        // stale mount makes File.exists()/canWrite() block in the kernel, so Robot()
        // never finishes and the Driver Station shows red code with enable locked out.
        // 2027/Systemcore: the robot user is "systemcore" (roboRIO used "lvuser").
        final String logPath = "/home/systemcore/logs";
        new java.io.File(logPath).mkdirs();
        Telemetry.log("LogPath", logPath);

        try {
            SignalLogger.setPath(logPath);
            SignalLogger.start();
            DataLogManager.start(logPath);
            DriverStation.startDataLog(DataLogManager.getLog());
        } catch (RuntimeException ex) {
            // Logging must not prevent the robot program from starting.
            DriverStationErrors.reportError("Failed to start logging: " + ex.getMessage(), ex.getStackTrace());
        }

        // Instantiate our RobotContainer.  This will perform all our button bindings, and put our
        // autonomous chooser on the dashboard.
        m_robotContainer = new RobotContainer();
        // 2027: setBrownoutVoltage was replaced by setBrownoutVoltages(brownout, recovery); the recovery
        // voltage must be >= brownout + 0.5 V.
        // TODO(systemcore): confirm the 6.6 V recovery threshold is what the team wants (roboRIO had none).
        RobotController.setBrownoutVoltages(Volts.of(6.1), Volts.of(6.6));
    }
    
    /**
     * This function is called every 20 ms, no matter the mode. Use this for items like diagnostics
     * that you want ran during disabled, autonomous, teleoperated and test.
     *
     * <p>This runs after the mode specific periodic functions, but before LiveWindow and
     * SmartDashboard integrated updating.
     */
    @Override
    public void robotPeriodic() {
        // Runs the Scheduler.  This is responsible for polling buttons, adding newly-scheduled
        // commands, running already-scheduled commands, removing finished or interrupted commands,
        // and running subsystem periodic() methods.  This must be called from the robot's periodic
        // block in order for anything in the Command-based framework to work.
        CommandScheduler.getInstance().run();
        m_robotContainer.logPower();
    }

    @Override
    public void disabledPeriodic() {
        m_robotContainer.publishBackupStartPoseDiagnostics();
    }

    @Override
    public void disabledInit() {
        try {
            SignalLogger.stop();
        } catch (RuntimeException ex) {
            DriverStationErrors.reportError("Failed to stop SignalLogger: " + ex.getMessage(), false);
        }
        // 0 = process every frame (needed for hub two-tag calibration while disabled).
        // Restore 150 after calibration to cut Limelight heat on the cart.
        LimelightHelpers.SetThrottle("limelight", 0);
    }

    @Override
    public void autonomousInit() {
        try {
            SignalLogger.start();
        } catch (RuntimeException ex) {
            DriverStationErrors.reportError("Failed to start SignalLogger: " + ex.getMessage(), false);
        }
        // Full processing speed for autonomous (throttle = 0)
        LimelightHelpers.SetThrottle("limelight", 0);
    }

    @Override
    public void teleopInit() {
        try {
            SignalLogger.start();
        } catch (RuntimeException ex) {
            DriverStationErrors.reportError("Failed to start SignalLogger: " + ex.getMessage(), false);
        }
        // Full processing speed for teleop (throttle = 0)
        LimelightHelpers.SetThrottle("limelight", 0);
    }
}
