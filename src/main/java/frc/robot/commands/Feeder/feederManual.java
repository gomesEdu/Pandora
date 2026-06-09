// =======================
// feederManual.java
// =======================
package frc.robot.commands.Feeder;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.feederSubsystem;

public class feederManual extends Command {

  private final feederSubsystem feeder;
  private final double speed;

  public feederManual(feederSubsystem feeder, double speed) {
    this.feeder = feeder;
    this.speed = speed;
    addRequirements(feeder);
  }

  @Override
  public void execute() {
    feeder.setManual(speed);
  }

  @Override
  public void end(boolean interrupted) {
    feeder.stopFeeder();
  }

  @Override
  public boolean isFinished() {
    return false;
  }
}
