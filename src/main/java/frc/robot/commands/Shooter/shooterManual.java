package frc.robot.commands.Shooter;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.shooterSubsystem;

public class shooterManual extends Command {

  private final shooterSubsystem shooter;
  private final double speed;

  public shooterManual(shooterSubsystem shooter, double speed) {
    this.shooter = shooter;
    this.speed = speed;
    addRequirements(shooter);
  }

  @Override
  public void execute() {
    shooter.setSpeed(speed);
  }

  @Override
  public void end(boolean interrupted) {
    shooter.stopShooter();
  }

  @Override
  public boolean isFinished() {
    return false; // roda enquanto botão estiver pressionado
  }
}
