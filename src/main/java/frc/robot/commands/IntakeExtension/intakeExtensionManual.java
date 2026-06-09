package frc.robot.commands.IntakeExtension;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.intakeExtensionSubsystem;

public class intakeExtensionManual extends Command {

  private final intakeExtensionSubsystem subsystem;
  private final double speed;

  public intakeExtensionManual(intakeExtensionSubsystem subsystem, double speed) {
    this.subsystem = subsystem;
    this.speed = speed;
    addRequirements(subsystem);
  }

  @Override
  public void execute() {
    subsystem.manualRaw(speed);
    // usa manualRaw para ignorar fins de curso
  }

  @Override
  public void end(boolean interrupted) {
    subsystem.stop();
  }

  @Override
  public boolean isFinished() {
    boolean myEnd = false;
    if (speed < 0.0 && subsystem.isExtended()) {
      myEnd = true;
    }
    return myEnd; 
  }
}
