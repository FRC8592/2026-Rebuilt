// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.MetersPerSecond;

import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Command.InterruptionBehavior;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.Constants.CONTROLLERS;
import frc.robot.Constants.VISION;
import frc.robot.Constants.Toggles;
import frc.robot.subsystems.OdometryUpdates;
import frc.robot.subsystems.swerve.CommandSwerveDrivetrain;
import frc.robot.subsystems.swerve.Swerve;
import frc.robot.subsystems.swerve.Telemetry;
import frc.robot.subsystems.swerve.TunerConstants;
import frc.robot.subsystems.vision.Vision;

public class RobotContainer {
  private static final CommandXboxController driverController =
      new CommandXboxController(CONTROLLERS.DRIVER_PORT);

  // Robot subsystems
  private final CommandSwerveDrivetrain drivetrain;
  private final Swerve swerve;

  // CTRE's drive-state publisher. Its constructor starts the Phoenix SignalLogger, which is
  // what writes the .hoot files the SysId tool reads, so it stays wired even when SysId is off.
  private final Telemetry driveTelemetry = new Telemetry(CodeConstants.SWERVE.MAX_SPEED.in(MetersPerSecond));

  // Vision is optional on this chassis: null unless toggles.useVision is true.
  private final Vision vision;
  private final OdometryUpdates odometryUpdates;

  // Driver Controls
  private final Trigger RESET_HEADING = driverController.back();
  private final Trigger ROBOT_RELATIVE = driverController.y();
  private final Trigger SLOW_MODE = driverController.a();
  private final Trigger LESS_SLOW_MODE = driverController.povUp();
  private final Trigger HEADING_LOCK = driverController.rightBumper();
  private final Trigger LOCK_WHEELS = driverController.x();

  /**
   * The container for the robot. Contains subsystems, OI devices, and commands.
   */
  public RobotContainer() {
    if (Toggles.useDrive) {
      drivetrain = TunerConstants.createDrivetrain();
      drivetrain.registerTelemetry(driveTelemetry::telemeterize);
      swerve = new Swerve(drivetrain);
    } else {
      swerve = null;
      drivetrain = null;
    }

    if (Toggles.useVision) {
      vision = new Vision(VISION.CAMERA_NAME, Constants.VISION.CAMERA_OFFSETS);
    } else {
      vision = null;
    }

    // Vision poses go into swerve odometry, so there's nothing to update without a drivetrain.
    if (Toggles.useVision && Toggles.useDrive) {
      odometryUpdates = new OdometryUpdates(vision, swerve);
    } else {
      odometryUpdates = null;
    }

    configureBindings();
    configureDefaults();
  }

  /**
   * Use this method to define your trigger->command mappings. Triggers can be created via the
   * {@link Trigger#Trigger(java.util.function.BooleanSupplier)} constructor with an arbitrary
   * predicate, or via the named factories in
   * {@link edu.wpi.first.wpilibj2.command.button.CommandGenericHID}'s subclasses for
   * {@link CommandXboxController
   * Xbox}/{@link edu.wpi.first.wpilibj2.command.button.CommandPS4Controller PS4} controllers or
   * {@link edu.wpi.first.wpilibj2.command.button.CommandJoystick Flight joysticks}.
   */
  private void configureBindings() {
    // SysId takes over the face buttons, so it's one mode or the other. Pick the routine with
    // drivetrain.setSysIdRoutine(...) before running, or leave it on the default (steer).
    if (Toggles.useSysId && Toggles.useDrive) {
      driverController.a().whileTrue(swerve.sysIdQuasistatic(SysIdRoutine.Direction.kForward));
      driverController.b().whileTrue(swerve.sysIdQuasistatic(SysIdRoutine.Direction.kReverse));
      driverController.x().whileTrue(swerve.sysIdDynamic(SysIdRoutine.Direction.kForward));
      driverController.y().whileTrue(swerve.sysIdDynamic(SysIdRoutine.Direction.kReverse));
      return;
    }

    if (Toggles.useDrive) {
      RESET_HEADING.onTrue(swerve.runOnce(() -> swerve.resetHeading()));
      SLOW_MODE.onTrue(swerve.runOnce(() -> swerve.setSnailMode()));
      LESS_SLOW_MODE.onTrue(swerve.runOnce(() -> swerve.setLessSlowMode()));

      ROBOT_RELATIVE.onTrue(Commands.runOnce(() -> swerve.setRobotRelative(true)).ignoringDisable(true))
          .onFalse(Commands.runOnce(() -> swerve.setRobotRelative(false)).ignoringDisable(true));

      HEADING_LOCK.whileTrue(swerve.run(() -> {
        ChassisSpeeds speeds = swerve.processJoystickInputs(-driverController.getLeftX(),
            -driverController.getLeftY(), 0.0);

        swerve.driveAtHeading(speeds);
      }));

      LOCK_WHEELS.onTrue(swerve.run(() -> swerve.brake()))
          .onFalse(swerve.runOnce(() -> swerve.getCurrentCommand().cancel()));
    }
  }

  /**
   * Place any default subsystem commands here
   */
  private void configureDefaults() {
    if (Toggles.useDrive) {
      // Set the swerve's default command to drive with joysticks
      setDefaultCommand(swerve, swerve.run(() -> {
        swerve.drive(swerve.processJoystickInputs(-driverController.getLeftX(),
            -driverController.getLeftY(), -driverController.getRightX()));
      }).withInterruptBehavior(InterruptionBehavior.kCancelSelf));
    }
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    // This chassis has no autonomous routines. PathPlanner was removed along with the
    // mechanisms it drove.
    return Commands.none();
  }

  /**
   * Selects which SysId routine the characterization bindings run. Only meaningful when
   * {@code toggles.useSysId} is true.
   *
   * @param target the mechanism to characterize
   */
  public void setSysIdRoutine(CommandSwerveDrivetrain.SysIdTarget target) {
    drivetrain.setSysIdRoutine(target);
  }

  /**
   * Sets the default command for a subsystem.
   *
   * @param subsystem
   * @param command
   */
  private void setDefaultCommand(SubsystemBase subsystem, Command command) {
    if (command.getInterruptionBehavior() == InterruptionBehavior.kCancelSelf) {
      subsystem.setDefaultCommand(command);
    } else {
      // If you want to force-allow setting a cancel-incoming default command,
      // directly call subsystem.setDefaultCommand() instead
      throw new UnsupportedOperationException("Can't set a default command that cancels incoming!");
    }
  }
}
