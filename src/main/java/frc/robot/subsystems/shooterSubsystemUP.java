// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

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

import frc.robot.constants;

public class shooterSubsystemUP extends SubsystemBase {
  private SparkMax motor;
  private SparkMaxConfig motorConfig;
  private SparkClosedLoopController closedLoopController;
  private RelativeEncoder encoder;

  private double targetRPM = 0.0;

  // ===== AJUSTE LINEAR DISTÂNCIA -> POTÊNCIA =====
  // Mantidos para não quebrar o restante do projeto
  private static final double kPowerSlopePerMm = 0.00020182529335071705;
  private static final double kPowerIntercept = 0.11558018252933512;

  private static final double kMinDistanceMm = 2375.0;
  private static final double kMaxDistanceMm = 4000.0;

  private static final double kMinPower = 0.60;
  private static final double kMaxPower = 0.92;

  // ===== AJUSTE LINEAR DISTÂNCIA -> RPM =====
  // Troque depois pelos valores medidos por você
  private static final double kRpmSlopePerMm = 1.0;
  private static final double kRpmIntercept = 0.0;

  private static final double kMinRPM = 2000.0;
  private static final double kMaxRPM = 6000.0;

  /** Creates a new shooterSubsystem. */
  public shooterSubsystemUP() {
    motor = new SparkMax(31, MotorType.kBrushless);
    closedLoopController = motor.getClosedLoopController();
    encoder = motor.getEncoder();

    /*
     * Create a new SPARK MAX configuration object. This will store the
     * configuration parameters for the SPARK MAX that we will set below.
     */
    motorConfig = new SparkMaxConfig();

    /*
     * Configure the encoder. For this specific example, we are using the
     * integrated encoder of the NEO, and we don't need to configure it. If
     * needed, we can adjust values like the position or velocity conversion
     * factors.
     */
    motorConfig.encoder
        .positionConversionFactor(1)
        .velocityConversionFactor(1);

    /*
     * Configure the closed loop controller. We want to make sure we set the
     * feedback sensor as the primary encoder.
     */
    motorConfig.closedLoop
        .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
        // Set PID values for position control. We don't need to pass a closed
        // loop slot, as it will default to slot 0.
        .p(0.4)
        .i(0)
        .d(0)
        .outputRange(-1, 1)
        // Set PID values for velocity control in slot 1
        .p(0.06, ClosedLoopSlot.kSlot1)
        .i(0, ClosedLoopSlot.kSlot1)
        .d(0, ClosedLoopSlot.kSlot1)
        .outputRange(-1, 1, ClosedLoopSlot.kSlot1).feedForward
        // kV is now in Volts, so we multiply by the nominal voltage (12V)
        .kV(12.0 / 5767, ClosedLoopSlot.kSlot1);

    motorConfig.closedLoop.maxMotion
        // Set MAXMotion parameters for position control. We don't need to pass
        // a closed loop slot, as it will default to slot 0.
        .cruiseVelocity(5000)
        .maxAcceleration(5000)
        .allowedProfileError(1)
        // Set MAXMotion parameters for velocity control in slot 1
        .maxAcceleration(5000, ClosedLoopSlot.kSlot1)
        .cruiseVelocity(6000, ClosedLoopSlot.kSlot1)
        .allowedProfileError(1, ClosedLoopSlot.kSlot1);

    /*
     * Apply the configuration to the SPARK MAX.
     *
     * kResetSafeParameters is used to get the SPARK MAX to a known state. This
     * is useful in case the SPARK MAX is replaced.
     *
     * kPersistParameters is used to ensure the configuration is not lost when
     * the SPARK MAX loses power. This is useful for power cycles that may occur
     * mid-operation.
     */
    motor.configure(motorConfig, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters);
  }

  @Override
  public void periodic() {
    SmartDashboard.putNumber("Shooter/RPM", getShooterRPM());
    SmartDashboard.putNumber("Shooter/TargetRPM", targetRPM);
    SmartDashboard.putNumber("Shooter/ErrorRPM", targetRPM - getShooterRPM());
    SmartDashboard.putNumber("Shooter/AppliedOutput", motor.getAppliedOutput());
  }

  public void setShooterRPM(double rpm) {
    targetRPM = rpm;
    closedLoopController.setSetpoint(
        rpm,
        ControlType.kMAXMotionVelocityControl,
        ClosedLoopSlot.kSlot1);
  }

  public void setTargetRPM(double rpm) {
    setShooterRPM(rpm);
  }

  public double getTargetRPM() {
    return targetRPM;
  }

  public boolean atSpeed(double toleranceRPM) {
    return Math.abs(getShooterRPM() - targetRPM) <= Math.abs(toleranceRPM);
  }

  public void stopShooter() {
    targetRPM = 0.0;
    motor.set(0.0);
  }

  public void setSpeed(double speed) {
    targetRPM = 0.0;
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
    double clampedDistance = clamp(distanceMm, kMinDistanceMm, kMaxDistanceMm);
    double rpm = kRpmSlopePerMm * clampedDistance + kRpmIntercept;
    return clamp(rpm, kMinRPM, kMaxRPM);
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