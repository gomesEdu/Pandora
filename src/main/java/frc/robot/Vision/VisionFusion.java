// File: src/main/java/frc/robot/Vision/VisionFusion.java
package frc.robot.Vision;

import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.networktables.DoubleArrayEntry;
import edu.wpi.first.networktables.TimestampedDoubleArray;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import frc.robot.subsystems.CommandSwerveDrivetrain;

import limelight.Limelight;

/**
 * MegaTag1 fusion using YALL (reads botpose_wpiblue directly from NT via YALL Limelight).
 *
 * Priority: limelight-back -> limelight-right
 * Always uses WPI Blue origin (Field2d / AdvantageScope expectation).
 */
public class VisionFusion extends SubsystemBase {
  private static final String ENTRY_MT1_BLUE = "botpose_wpiblue";

  private final CommandSwerveDrivetrain drivetrain;

  private final Limelight llBack = new Limelight("limelight-back");
  private final Limelight llRight = new Limelight("limelight-right");

  private final DoubleArrayEntry backEntry =
      llBack.getNTTable().getDoubleArrayTopic(ENTRY_MT1_BLUE).getEntry(new double[0]);
  private final DoubleArrayEntry rightEntry =
      llRight.getNTTable().getDoubleArrayTopic(ENTRY_MT1_BLUE).getEntry(new double[0]);

  public VisionFusion(CommandSwerveDrivetrain drivetrain) {
    this.drivetrain = drivetrain;
  }

  @Override
  public void periodic() {
    SmartDashboard.putNumber("Vision/Heartbeat", Timer.getFPGATimestamp());

    BotPoseSample back = readMt1Blue(backEntry);
    BotPoseSample right = readMt1Blue(rightEntry);

    SmartDashboard.putBoolean("Vision/BackPresent", back != null);
    SmartDashboard.putBoolean("Vision/RightPresent", right != null);

    SmartDashboard.putNumber("Vision/BackTags", back != null ? back.tagCount : 0);
    SmartDashboard.putNumber("Vision/RightTags", right != null ? right.tagCount : 0);

    BotPoseSample sel = (back != null && back.tagCount > 0) ? back
        : (right != null && right.tagCount > 0) ? right
        : null;

    if (sel == null) {
      SmartDashboard.putString("Vision/ActiveCam", "NONE");
      return;
    }

    SmartDashboard.putString("Vision/ActiveCam", sel.sourceName);
    SmartDashboard.putNumber("Vision/Timestamp", sel.timestampSeconds);

    drivetrain.addVisionMeasurement(
        sel.pose,
        sel.timestampSeconds,
        VecBuilder.fill(0.6, 0.6, Math.toRadians(90)) // MT1: geralmente não confie em theta
    );
  }

  /**
   * Reads Limelight MegaTag1 (MT1) botpose_wpiblue format:
   * [0..5]=pose3d (x,y,z,roll,pitch,yaw_deg)
   * [6]=latency_ms, [7]=tagCount, [8]=tagSpan, [9]=avgTagDist, [10]=avgTagArea, ...
   */
  private BotPoseSample readMt1Blue(DoubleArrayEntry entry) {
    TimestampedDoubleArray ts = entry.getAtomic();
    double[] a = ts.value;
    if (a == null || a.length < 11) return null;

    // x,y,yaw
    double x = a[0];
    double y = a[1];
    double yawDeg = a[5];

    // latency/tagCount
    double latencyMs = safeGet(a, 6);
    int tagCount = (int) safeGet(a, 7);

    if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(yawDeg)) return null;

    // NT timestamp is microseconds; adjust by latency like common LL examples do. :contentReference[oaicite:1]{index=1}
    double timestampSeconds = (ts.timestamp / 1_000_000.0) - (latencyMs / 1_000.0);

    Pose2d pose = new Pose2d(x, y, Rotation2d.fromDegrees(yawDeg));

    // identify source by comparing entry instance (cheap & stable)
    String src = (entry == backEntry) ? "limelight-back" : "limelight-right";
    return new BotPoseSample(src, pose, timestampSeconds, tagCount);
  }

  private static double safeGet(double[] a, int idx) {
    return (a != null && idx >= 0 && idx < a.length) ? a[idx] : 0.0;
  }

  private record BotPoseSample(String sourceName, Pose2d pose, double timestampSeconds, int tagCount) {}
}