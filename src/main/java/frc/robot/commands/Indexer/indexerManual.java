package frc.robot.commands.Indexer;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.indexerSubsystem;

public class indexerManual extends Command {

  private final indexerSubsystem indexer;
  private final double speed;

  public indexerManual(indexerSubsystem indexer, double speed) {
    this.indexer = indexer;
    this.speed = speed;
    addRequirements(indexer);
  }

  @Override
  public void execute() {
    indexer.setManual(speed);
  }

  @Override
  public void end(boolean interrupted) {
    indexer.stopIndexer();
  }

  @Override
  public boolean isFinished() {
    return false; // roda enquanto botão estiver pressionado
  }
}
