package frc.robot.commands.Shooter;

import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.robot.subsystems.shooterSubsystem;
import frc.robot.subsystems.indexerSubsystem;

public class stopShooting extends InstantCommand {

  public stopShooting(shooterSubsystem shooter, indexerSubsystem indexer) {
    super(() -> {
      indexer.stopIndexer();
      shooter.stopShooter();
    }, shooter, indexer);
  }
}
