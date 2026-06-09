//*************************************************** */
// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.FeedbackSensor;

public class shooterSubsystem extends SubsystemBase {
  private SparkMax motor;
  private SparkMaxConfig motorConfig;
  private SparkClosedLoopController closedLoopController;
  private RelativeEncoder encoder;

  // ===== AJUSTE LINEAR DISTÂNCIA -> POTÊNCIA =====
  // Mantidos do subsistema antigo para não quebrar o restante do projeto
  private static final double kPowerSlopePerMm = 0.00020182529335071705;
  private static final double kPowerIntercept = 0.11558018252933512;

  private static final double kMinDistanceMm = 2375.0;
  private static final double kMaxDistanceMm = 4000.0;

  private static final double kMinPower = 0.60;
  private static final double kMaxPower = 0.92;

  // ===== TABELA DISTÂNCIA -> RPM =====
  private static final double[] kDistanceMmTable = {
      2060.0, 2540.0, 3020.0, 3260.0
  };

  private static final double[] kRpmTable = {
      3000.0, 3400.0, 5100.0, 5850.0
  };

  /** Creates a new shooterSubsystem. */
  public shooterSubsystem() {

    motor = new SparkMax(19, MotorType.kBrushless);
    closedLoopController = motor.getClosedLoopController();
    encoder = motor.getEncoder();

    motorConfig = new SparkMaxConfig();
    motorConfig.encoder
        .positionConversionFactor(1)
        .velocityConversionFactor(1);

    motorConfig.closedLoop
        .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
        .p(0.4)
        .i(0)
        .d(0)
        .outputRange(-1, 1)
        .p(0.0001, ClosedLoopSlot.kSlot1)
        .i(0, ClosedLoopSlot.kSlot1)
        .d(0, ClosedLoopSlot.kSlot1)
        .outputRange(-1, 1, ClosedLoopSlot.kSlot1).feedForward
        .kV(12.0 / 5767, ClosedLoopSlot.kSlot1);

    motorConfig.closedLoop.maxMotion
        .cruiseVelocity(6000)
        .maxAcceleration(6000)
        .allowedProfileError(1)
        .maxAcceleration(5000, ClosedLoopSlot.kSlot1)
        .cruiseVelocity(6000, ClosedLoopSlot.kSlot1)
        .allowedProfileError(1, ClosedLoopSlot.kSlot1);

    motor.configure(motorConfig, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters);

    CommandScheduler.getInstance().registerSubsystem(this);
  }

  @Override
  public void periodic() {
    SmartDashboard.putNumber("Shooter/RPM", encoder.getVelocity());
  }

  public double getSpeed() {
    return encoder.getVelocity();
  }

  public void setShooterRPM(double rpm) {
    closedLoopController.setSetpoint(
        rpm,
        ControlType.kMAXMotionVelocityControl,
        ClosedLoopSlot.kSlot1);
  }

  public void stopShooter() {
    motor.set(0.0);
  }

  public void setSpeed(double speed) {
    motor.set(speed);
  }

  public double getShooterRPM() {
    return encoder.getVelocity();
  }

  public double getShooterBasePowerFromDistanceMm(double distanceMm) {
    double clampedDistance = clamp(distanceMm, kMinDistanceMm, kMaxDistanceMm);
    double power = kPowerSlopePerMm * clampedDistance + kPowerIntercept;
    return clamp(power, kMinPower, kMaxPower);
  }

  public double getShooterBasePowerFromDistanceMeters(double distanceMeters) {
    return getShooterBasePowerFromDistanceMm(distanceMeters * 1000.0);
  }

  public double getShooterCompensatedPowerFromDistanceMm(double distanceMm) {
    return getShooterBasePowerFromDistanceMm(distanceMm);
  }

  public double getShooterCompensatedPowerFromDistanceMeters(double distanceMeters) {
    return getShooterCompensatedPowerFromDistanceMm(distanceMeters * 1000.0);
  }

  public void setShooterPowerFromDistanceMm(double distanceMm) {
    setSpeed(getShooterCompensatedPowerFromDistanceMm(distanceMm));
  }

  public void setShooterPowerFromDistanceMeters(double distanceMeters) {
    setSpeed(getShooterCompensatedPowerFromDistanceMeters(distanceMeters));
  }

  public double getShooterTargetRPMFromDistanceMm(double distanceMm) {
    if (distanceMm <= kDistanceMmTable[0]) {
      return kRpmTable[0];
    }

    if (distanceMm >= kDistanceMmTable[kDistanceMmTable.length - 1]) {
      return kRpmTable[kRpmTable.length - 1];
    }

    for (int i = 0; i < kDistanceMmTable.length - 1; i++) {
      double d0 = kDistanceMmTable[i];
      double d1 = kDistanceMmTable[i + 1];
      double r0 = kRpmTable[i];
      double r1 = kRpmTable[i + 1];

      if (distanceMm >= d0 && distanceMm <= d1) {
        double t = (distanceMm - d0) / (d1 - d0);
        return r0 + t * (r1 - r0);
      }
    }

    return kRpmTable[kRpmTable.length - 1];
  }

  public double getShooterTargetRPMFromDistanceMeters(double distanceMeters) {
    return getShooterTargetRPMFromDistanceMm(distanceMeters * 1000.0);
  }

  public void setShooterRPMFromDistanceMm(double distanceMm) {
    setShooterRPM(getShooterTargetRPMFromDistanceMm(distanceMm));
  }

  public void setShooterRPMFromDistanceMeters(double distanceMeters) {
    setShooterRPM(getShooterTargetRPMFromDistanceMeters(distanceMeters));
  }

  private static double clamp(double value, double min, double max) {
    return Math.max(min, Math.min(max, value));
  }
}