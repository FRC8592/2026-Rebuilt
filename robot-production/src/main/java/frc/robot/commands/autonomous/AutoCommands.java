    package frc.robot.commands.autonomous;

import java.util.Set;

import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.events.EventTrigger;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.commands.Intake.SqueezeShootCommand;
import frc.robot.subsystems.IndexerState2;
import frc.robot.subsystems.Scoring;
import frc.robot.subsystems.IndexerState2.IndexerState;
import frc.robot.subsystems.IntakeState.Extension;
import frc.robot.subsystems.IntakeState.Extension.ExtensionState;
import frc.robot.subsystems.IntakeState.Rollers.RollerState;
import frc.robot.subsystems.IntakeState.Rollers;

public final class AutoCommands {
    public static void registerNamedCommands(Scoring scoring, Extension extension, Rollers rollers, IndexerState2 indexer) {
        NamedCommands.registerCommand("Shoot", indexer.setWantedStateCommand(IndexerState.RUNNING));
        NamedCommands.registerCommand("Reverse Shoot", indexer.setWantedStateCommand(IndexerState.REVERSE_RUNNING));
        NamedCommands.registerCommand("StopShoot", indexer.setWantedStateCommand(IndexerState.STOP));
        NamedCommands.registerCommand("ToggleHubTracking", scoring.toggleTrackingCommand());

        // NamedCommands.registerCommand("SqueezeShoot", scoring.indexer.runIndexerCommand().andThen(new SqueezeShootCommand(extension, rollers).withTimeout(0.15)));
        
    }


    public static void registerEventTriggers(Extension extension, Rollers rollers, IndexerState2 indexer) {
        new EventTrigger("RunIntake").onTrue(rollers.setWantedStateCommand(RollerState.FORWARD));
        new EventTrigger("DeployIntake").onTrue(extension.setWantedStateCommand(ExtensionState.OUT).withTimeout(0.05));
        new EventTrigger("StopIntake")
                .onTrue(rollers.setWantedStateCommand(RollerState.STOP).andThen(extension.setWantedStateCommand(ExtensionState.STOP)));
    }

    public static void registerAll(Scoring scoring, Extension extension, Rollers rollers, IndexerState2 indexer) {
        registerNamedCommands(scoring, extension, rollers, indexer);
        registerEventTriggers(extension, rollers, indexer);
    }

    private AutoCommands() {
    }
}