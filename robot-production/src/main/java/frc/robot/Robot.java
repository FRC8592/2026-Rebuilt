// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedPowerDistribution;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;

import edu.wpi.first.net.WebServer;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.PowerDistribution.ModuleType;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.utils.stormconfig.TunableBackend;

/**
 * The methods in this class are called automatically corresponding to each mode, as described in
 * the TimedRobot documentation. If you change the name of this class or the package after creating
 * this project, you must also update the Main.java file in the project.
 */
public class Robot extends LoggedRobot {
  private Command m_autonomousCommand;
  private final RobotContainer m_robotContainer;

  // Field required for simulation
  public static Field2d FIELD = new Field2d();

  private Timer mTimer = new Timer();
  private static final int AUTO_TIME = 20;
  private static final int TELEOP_TIME = 140;
  private static final String AUTO_TIME_KEY = "AutoTime";
  private static final String TELOP_TIME_KEY = "TelopTime";

  /**
   * This function is run when the robot is first started up and should be used for any
   * initialization code.
   */
  public Robot() {

    //
    // AdvantageKit Metadata. Update for each competition.
    //
    Logger.recordMetadata("Team", "8592");
    Logger.recordMetadata("Robot", "chassis-swerve-only");
    Logger.recordMetadata("Year", "2026");

    //
    // Enable AdvantageKit logging
    // The file name on the USB drive should automatically be renamed to include the match
    // information
    //
    if (isReal()) {
      Logger.addDataReceiver(new WPILOGWriter()); // Log to a USB stick ("/U/logs")
      // Logger.addDataReceiver(new WPILOGWriter("/media/sda1/"));
      Logger.addDataReceiver(new NT4Publisher()); // Publish data to NetworkTables
    } else {
      /*
       * In normal simulator runs we want live NetworkTables + sim timing.
       * Replay mode is only enabled when AKIT_LOG_PATH is explicitly provided.
       */
      String replayPath = System.getenv("AKIT_LOG_PATH");
      if (replayPath != null && !replayPath.isBlank()) {
        setUseTiming(false); // Run as fast as possible in replay mode
        String logPath = LogFileUtil.findReplayLog(); // Pull replay log from env var/AdvantageScope
        Logger.setReplaySource(new WPILOGReader(logPath)); // Read replay log
        Logger.addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim"))); // Save outputs to a new log
      } else {
        Logger.addDataReceiver(new WPILOGWriter()); // Save sim logs locally
        Logger.addDataReceiver(new NT4Publisher()); // Publish live sim telemetry/chooser to dashboards
      }
    }

    // Not every chassis has a power distribution module wired up, and asking for one that isn't
    // there throws. power.* in config.conf says whether to log it and which CAN ID it's on.
    if (Constants.Power.logPowerDistribution) {
      LoggedPowerDistribution.getInstance(Constants.Power.moduleID,
          Constants.Power.isRevPdh ? ModuleType.kRev : ModuleType.kCTRE);
    }
    Logger.start();

    // Serves the deploy directory on port 5800, so Elastic's "Download from Robot" can fetch elastic-layout.json
    if (Constants.Toggles.useWebServer) {
      WebServer.start(5800, Filesystem.getDeployDirectory().getPath());
    }

    // Put the field onto the SmarthDashboard for use in simulation (may not be necessary)
    SmartDashboard.putData("Field", FIELD);

    // Instantiate our RobotContainer. This will perform all our button bindings,
    // and put our autonomous chooser on the dashboard.
    m_robotContainer = new RobotContainer();
    SmartDashboard.putNumber(TELOP_TIME_KEY, 0);
    SmartDashboard.putNumber(AUTO_TIME_KEY, 0);

  }


  /**
   * This function is called every 20 ms, no matter the mode. Use this for items like diagnostics
   * that you want ran during disabled, autonomous, teleoperated and test.
   *
   * <p>
   * This runs after the mode specific periodic functions, but before LiveWindow and SmartDashboard
   * integrated updating.
   */
  @Override
  public void robotPeriodic() {
    // Runs the Scheduler. This is responsible for polling buttons, adding
    // newly-scheduled commands, running already-scheduled commands, removing
    // finished or interrupted commands, and running subsystem periodic()
    // methods. This must be called from the robot's periodic block in order for
    // anything in the Command-based framework to work.
    CommandScheduler.getInstance().run();
    TunableBackend.update(); // dashboard changes to Constants tunables, then their onTune callbacks
  }

  /** This function is called once each time the robot enters Disabled mode. */
  @Override
  public void disabledInit() {
    // Cancel everything so no autonomous action resumes when the robot is enabled again.
    CommandScheduler.getInstance().cancelAll();
    m_autonomousCommand = null;
  }

  @Override
  public void disabledExit() {}

  @Override
  public void disabledPeriodic() {
    // Nothing to do. Swerve, Vision and OdometryUpdates are all SubsystemBase, so
    // CommandScheduler.run() in robotPeriodic() already calls their periodic() while disabled.
  }

  /**
   * This autonomous runs the autonomous command selected by your {@link RobotContainer} class.
   */
  @Override
  public void autonomousInit() {
    m_autonomousCommand = m_robotContainer.getAutonomousCommand();

    // schedule the autonomous command (example)
    if (m_autonomousCommand != null) {
      CommandScheduler.getInstance().schedule(m_autonomousCommand);
    }
    mTimer.restart();
    mTimer.start();
    SmartDashboard.putNumber(AUTO_TIME_KEY, AUTO_TIME - (int)mTimer.get());
  }

  /** This function is called periodically during autonomous. */
  @Override
  public void autonomousPeriodic() {
    SmartDashboard.putNumber(AUTO_TIME_KEY, AUTO_TIME - (int)mTimer.get());
  }

  @Override
  public void autonomousExit() {
    mTimer.stop();
  }

  @Override
  public void teleopInit() {
    SmartDashboard.putNumber(TELOP_TIME_KEY, TELEOP_TIME);

    boolean cancelledAuto = false;

    // This makes sure that the autonomous stops running when
    // teleop starts running. If you want the autonomous to
    // continue until interrupted by another command, remove
    // this line or comment it out.
    if (m_autonomousCommand != null) {
      cancelledAuto = true;
      CommandScheduler.getInstance().cancel(m_autonomousCommand);
      Logger.recordOutput(Constants.SHARED.LOG_FOLDER + "CancelledAutoCommand", cancelledAuto);
    }
    mTimer.restart();
    mTimer.start();
    SmartDashboard.putNumber(TELOP_TIME_KEY, TELEOP_TIME - (int)mTimer.get());
  }

  /** This function is called periodically during teleop. */
  @Override
  public void teleopPeriodic() {
    SmartDashboard.putNumber(TELOP_TIME_KEY, TELEOP_TIME - (int)mTimer.get());
  }

  @Override
  public void teleopExit() {
    mTimer.stop();
  }

  @Override
  public void testInit() {
    // Cancels all running commands at the start of test mode.
    CommandScheduler.getInstance().cancelAll();
  }

  /** This function is called periodically during test mode. */
  @Override
  public void testPeriodic() {}

  @Override
  public void testExit() {}

  /** This function is called once when the robot is first started up. */
  @Override
  public void simulationInit() {}

  /** This function is called periodically whilst in simulation. */
  @Override
  public void simulationPeriodic() {}
}
