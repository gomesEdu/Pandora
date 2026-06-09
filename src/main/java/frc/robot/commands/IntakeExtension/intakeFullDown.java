package frc.robot.commands.IntakeExtension;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.intakeExtensionSubsystem;;

public class intakeFullDown extends Command {
  private final intakeExtensionSubsystem subsystem;

  private final double speed;

  public intakeFullDown(intakeExtensionSubsystem subsystem, double speed) {
    this.subsystem = subsystem;
    this.speed = speed;
    addRequirements(subsystem);
  }

  @Override
  public void initialize() {
  }

  @Override
  public void execute() {
  }

  @Override
  public void end(boolean interrupted) {
  }

  @Override
  public boolean isFinished() {
    return false;
  }
}
