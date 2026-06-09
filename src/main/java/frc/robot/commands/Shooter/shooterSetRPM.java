package frc.robot.commands.Shooter;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.shooterSubsystem;
//import frc.robot.subsystems.shooterSubsystemUP;

public class shooterSetRPM extends Command {

  private final shooterSubsystem shooter;
  private final double targetRPM;

  public shooterSetRPM(shooterSubsystem shooter, double rpm) {
    this.shooter = shooter;
    this.targetRPM = rpm;
    addRequirements(shooter);
  }

  @Override
  public void initialize() {
    System.out.println("shooterSetRPM initialize");
  }

  @Override
  public void execute() {
    shooter.setShooterRPM(targetRPM);
    System.out.println(targetRPM);
  }

  @Override
  public boolean isFinished() {
    return false;
  }

  @Override
  public void end(boolean interrupted) {
    shooter.stopShooter();
  }
}