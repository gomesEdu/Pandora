package frc.robot.subsystems;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.constants;

public class turretSubsystem extends SubsystemBase {

  private final TalonFX m_turretAngleMotor = new TalonFX(constants.turret.KRAKEN_ID, "RIO");
  private final MotionMagicVoltage m_mmReq = new MotionMagicVoltage(0);

  // Sensores magnéticos invertidos
  private final DigitalInput m_reed_0_degree = new DigitalInput(constants.turret.MAGNET_0_DEGREE_DIO);
  private final DigitalInput m_reed_355_degree = new DigitalInput(constants.turret.MAGNET_355_DEGREE_DIO);

  private double desiredAngle = 0.0;

  // NOVO RANGE
  private static final double kMinDeg = -90.0;
  private static final double kMaxDeg = 90.0;

  // Conversão atual
  private static final double kDegPerRotorRot = 8.177444444444444;
  private static final double kRotorRotPerDeg = 1.0 / kDegPerRotorRot;

  private static final double kMaxEncPos = kMaxDeg * kRotorRotPerDeg;
  private static final double kMaxEncNeg = kMinDeg * kRotorRotPerDeg;

  private static final double kDebounceSec = 0.20;

  private double lastZeroTime = 0.0;
  private double lastMaxTime = 0.0;

  private boolean lastZeroDetected = false;
  private boolean lastMaxDetected = false;

  public turretSubsystem() {
    krakenConfig();
    resetTurretEncoder();

    SmartDashboard.putNumber("Turret DegPerRotorRot", kDegPerRotorRot);
    SmartDashboard.putNumber("Turret RotorRotPerDeg", kRotorRotPerDeg);
  }

  @Override
  public void periodic() {
    boolean zeroNow = stopDetected();
    boolean maxNow = stopDetectedMax();

    SmartDashboard.putNumber("Turret Position (rotorRot)", getTurretBaseEncoder());
    SmartDashboard.putNumber("Turret Angle (deg)", getTurretAngleDeg());
    SmartDashboard.putNumber("Turret Desired Angle (deg)", desiredAngle);

    SmartDashboard.putBoolean("Reed 0deg RAW", m_reed_0_degree.get());
    SmartDashboard.putBoolean("Reed 355deg RAW", m_reed_355_degree.get());
    SmartDashboard.putBoolean("Reed 0deg (ativo)", zeroNow);
    SmartDashboard.putBoolean("Reed 355deg (ativo)", maxNow);

    double now = Timer.getFPGATimestamp();

    // Se quiser manter esses sensores só para monitoramento, deixa assim.
    // Se eles não correspondem mais aos extremos reais, não use para corrigir posição.
    if (zeroNow && !lastZeroDetected) {
      if (now - lastZeroTime > kDebounceSec) {
        lastZeroTime = now;
      }
    }

    if (maxNow && !lastMaxDetected) {
      if (now - lastMaxTime > kDebounceSec) {
        lastMaxTime = now;
      }
    }

    lastZeroDetected = zeroNow;
    lastMaxDetected = maxNow;
  }

  public void turretBaseManualControl(double speed) {
    double rotor = getTurretBaseEncoder();

    if (speed > 0 && rotor < kMaxEncPos) {
      m_turretAngleMotor.set(speed);
    } else if (speed < 0 && rotor > kMaxEncNeg) {
      m_turretAngleMotor.set(speed);
    } else {
      m_turretAngleMotor.set(0.0);
    }
  }

  public void setDesiredAngle(double angleDeg) {
    desiredAngle = clamp(angleDeg, kMinDeg, kMaxDeg);
  }

  public boolean isAtDesiredAngle() {
    return Math.abs(getTurretAngleDeg() - desiredAngle) < 1.0;
  }

  public double getTurretBaseEncoder() {
    return m_turretAngleMotor.getRotorPosition().getValueAsDouble();
  }

  public double getTurretAngleDeg() {
    double rotor = clamp(getTurretBaseEncoder(), kMaxEncNeg, kMaxEncPos);
    return rotor * kDegPerRotorRot;
  }

  public void turretSetPosition(double desiredAngleDeg) {
    desiredAngle = clamp(desiredAngleDeg, kMinDeg, kMaxDeg);

    double setpointEnc = desiredAngle * kRotorRotPerDeg;
    setpointEnc = clamp(setpointEnc, kMaxEncNeg, kMaxEncPos);

    m_turretAngleMotor.setControl(m_mmReq.withPosition(setpointEnc));
  }

  private static double clamp(double valor, double lo, double hi) {
    return Math.max(lo, Math.min(valor, hi));
  }

  public void resetTurretEncoder() {
    m_turretAngleMotor.setPosition(0.0);
  }

  public void krakenConfig() {
    TalonFXConfiguration cfg = new TalonFXConfiguration();

    cfg.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    cfg.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;

    MotionMagicConfigs mm = cfg.MotionMagic;
   // mm.withMotionMagicCruiseVelocity(RotationsPerSecond.of(160))
     // .withMotionMagicAcceleration(RotationsPerSecondPerSecond.of(280))
    //  .withMotionMagicJerk(RotationsPerSecondPerSecond.per(Second).of(440));

      mm.withMotionMagicCruiseVelocity(RotationsPerSecond.of(1800))
      .withMotionMagicAcceleration(RotationsPerSecondPerSecond.of(3200))
      .withMotionMagicJerk(RotationsPerSecondPerSecond.per(Second).of(3500));

    Slot0Configs slot0 = cfg.Slot0;
    slot0.kS = 0.25;
    slot0.kV = 0.30;
    slot0.kA = 0.03;
    //slot0.kP = 20;
    slot0.kP = 30;
    slot0.kI = 0;
    slot0.kD = 0.1;

    StatusCode status = StatusCode.StatusCodeNotInitialized;
    for (int i = 0; i < 5; ++i) {
      status = m_turretAngleMotor.getConfigurator().apply(cfg);
      if (status.isOK()) break;
    }
    if (!status.isOK()) {
      System.out.println("Could not configure device. Error: " + status.toString());
    }
  }

  public boolean stopDetected() {
    return !m_reed_0_degree.get();
  }

  public boolean stopDetectedMax() {
    return !m_reed_355_degree.get();
  }
}