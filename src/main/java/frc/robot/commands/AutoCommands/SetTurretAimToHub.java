package frc.robot.commands.AutoCommands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.InstantCommand;

import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.turretSubsystem;

public class SetTurretAimToHub extends InstantCommand {

  private final turretSubsystem turret;
  private final CommandSwerveDrivetrain drivetrain;

  // HUBs no campo (m)
  private final Translation2d hubBlue = new Translation2d(4.611, 4.021);
  private final Translation2d hubRed  = new Translation2d(11.910, 4.021);

  // Offset da turreta no robô (5.5" para trás)
  private static final Translation2d kTurretOffsetRobot =
      new Translation2d(-Units.inchesToMeters(5.5), 0.0);

  public SetTurretAimToHub(turretSubsystem turret, CommandSwerveDrivetrain drivetrain) {
    this.turret = turret;
    this.drivetrain = drivetrain;
    addRequirements(turret);
  }

  @Override
  public void initialize() {

    Pose2d robotPose = drivetrain.getState().Pose;

    Translation2d hub =
        DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue) == DriverStation.Alliance.Red
            ? hubRed
            : hubBlue;

    // posição real da turreta no campo
    Translation2d turretFieldPos =
        robotPose.getTranslation().plus(kTurretOffsetRobot.rotateBy(robotPose.getRotation()));

    double dx = hub.getX() - turretFieldPos.getX();
    double dy = hub.getY() - turretFieldPos.getY();

    // ângulo no campo
    double angleFieldRad = Math.atan2(dy, dx);

    // relativo ao robô
    double angleRobotRad =
        MathUtil.angleModulus(angleFieldRad - robotPose.getRotation().getRadians());

    double angleDeg = Math.toDegrees(angleRobotRad);

    // mantém igual ao seu sistema mecânico
    angleDeg = -angleDeg;

    // converte para 0..359
    while (angleDeg < 0.0) angleDeg += 360.0;
    while (angleDeg >= 360.0) angleDeg -= 360.0;

    angleDeg = MathUtil.clamp(angleDeg, 0.0, 359.0);

    turret.turretSetPosition(angleDeg);
  }
}