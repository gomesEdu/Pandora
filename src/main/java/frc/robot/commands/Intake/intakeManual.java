package frc.robot.commands.Intake;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.intakeSubsystem;

public class intakeManual extends Command {

  private final intakeSubsystem intake;
  private final double speed;

  public intakeManual(intakeSubsystem intake, double speed) {
    this.intake = intake;
    this.speed = speed;
    addRequirements(intake);
  }

  @Override
  public void execute() {
    intake.setSpeed(speed);
//System.out.println("Intake: ligado!");
  }

  @Override
  public void end(boolean interrupted) {
    intake.stopIntake();
  }

  @Override
  public boolean isFinished() {
    return false; // roda enquanto botão estiver pressionado
  }
}
