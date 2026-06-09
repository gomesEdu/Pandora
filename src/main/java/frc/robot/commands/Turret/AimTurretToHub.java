package frc.robot.commands.Turret;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;

import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.turretSubsystem;

public class AimTurretToHub extends Command {
  private final turretSubsystem turret;
  private final CommandSwerveDrivetrain drivetrain;

  private final Translation2d hubBlue = new Translation2d(4.611, 4.021);
  private final Translation2d hubRed  = new Translation2d(11.910, 4.021);

  // Turreta 5.5" para trás do centro do robô
  private static final Translation2d kTurretOffsetRobot =
      new Translation2d(-Units.inchesToMeters(5.5), 0.0);

  public AimTurretToHub(turretSubsystem turret, CommandSwerveDrivetrain drivetrain) {
    this.turret = turret;
    this.drivetrain = drivetrain;
    addRequirements(turret);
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

    double dx = hub.getX() - turretFieldPos.getX();
    double dy = hub.getY() - turretFieldPos.getY();

    // Ângulo absoluto no campo
    double angleFieldRad = Math.atan2(dy, dx);

    // Ângulo relativo ao robô, assumindo 0 = frente do robô
    double angleRobotRad =
        MathUtil.angleModulus(angleFieldRad - robotPose.getRotation().getRadians());

    double angleDeg = Math.toDegrees(angleRobotRad);

    // Converte de:
    // 0 = frente
    // para:
    // 0 = traseira
    angleDeg += 180.0;

    // Traz para faixa -180..180
    while (angleDeg > 180.0) {
      angleDeg -= 360.0;
    }
    while (angleDeg < -180.0) {
      angleDeg += 360.0;
    }

    // Sua turreta só gira de -90 a +90
    angleDeg = MathUtil.clamp(angleDeg, -90.0, 90.0);

    turret.turretSetPosition(angleDeg);
  }

  @Override
  public boolean isFinished() {
    return false;
  }
}