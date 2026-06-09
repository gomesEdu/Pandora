package frc.robot.commands.ShooterHood;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.shooterHoodSubsystem;

public class shooterHoodManual extends Command {

  private final shooterHoodSubsystem hood;
  private final double speed;

  public shooterHoodManual(shooterHoodSubsystem hood, double speed) {
    this.hood = hood;
    this.speed = speed;
    addRequirements(hood);
  }

  @Override
  public void execute() {
    hood.setHoodSpeed(speed);
  }

  @Override
  public void end(boolean interrupted) {
    hood.stopHood();
  }

  @Override
  public boolean isFinished() {
    return false;
  }
}
