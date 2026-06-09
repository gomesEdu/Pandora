/*package frc.robot.Vision;

import java.util.Optional;

import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import frc.robot.subsystems.CommandSwerveDrivetrain;

import limelight.Limelight;
import limelight.networktables.LimelightPoseEstimator;
import limelight.networktables.LimelightPoseEstimator.EstimationMode;
import limelight.networktables.PoseEstimate;

public class VisionFusion extends SubsystemBase {
  private final CommandSwerveDrivetrain drivetrain;

  private final Limelight lll = new Limelight("limelight-left"); // nome exato na LL
  private final LimelightPoseEstimator pe = lll.createPoseEstimator(EstimationMode.MEGATAG1);

  public VisionFusion(CommandSwerveDrivetrain drivetrain) {
    this.drivetrain = drivetrain;
  }

  @Override
  public void periodic() {
    Optional<PoseEstimate> estOpt = pe.getAlliancePoseEstimate(); // pose no frame correto da aliança
    if (estOpt.isEmpty()) return;

    PoseEstimate est = estOpt.get();
    if (!est.hasData || est.tagCount <= 0) return;

    drivetrain.addVisionMeasurement(
        est.pose.toPose2d(),
        est.timestampSeconds,
        VecBuilder.fill(0.6, 0.6, Math.toRadians(90)) // stddev exemplo
    );
  }
}
*/