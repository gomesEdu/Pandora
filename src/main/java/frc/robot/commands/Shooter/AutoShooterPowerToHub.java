package frc.robot.commands.Shooter;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.shooterSubsystem;

public class AutoShooterPowerToHub extends Command {
  private final shooterSubsystem shooter;
  private final CommandSwerveDrivetrain drivetrain;

  private final Translation2d hubBlue = new Translation2d(4.611, 4.021);
  private final Translation2d hubRed  = new Translation2d(11.910, 4.021);

  // mesma posição da turreta que você usou no autoaim
  private static final Translation2d kTurretOffsetRobot =
      new Translation2d(-Units.inchesToMeters(5.5), 0.0);

  public AutoShooterPowerToHub(shooterSubsystem shooter, CommandSwerveDrivetrain drivetrain) {
    this.shooter = shooter;
    this.drivetrain = drivetrain;
    addRequirements(shooter);
  }

  @Override
  public void execute() {
    Pose2d robotPose = drivetrain.getState().Pose;

    Translation2d hub =
        DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue) == DriverStation.Alliance.Red
            ? hubRed
            : hubBlue;

    Translation2d turretFieldPos =
        robotPose.getTranslation().plus(kTurretOffsetRobot.rotateBy(robotPose.getRotation()));

    double distanceMeters = turretFieldPos.getDistance(hub);

    shooter.setShooterPowerFromDistanceMeters(distanceMeters);
  }

  @Override
  public void end(boolean interrupted) {
    shooter.stopShooter();
  }

  @Override
  public boolean isFinished() {
    return false;
  }
}