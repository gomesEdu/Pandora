package frc.robot.subsystems;

import static edu.wpi.first.units.Units.RotationsPerSecond;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.constants;

public class indexerSubsystem extends SubsystemBase {

  private double targetRPM = 0.0;

  // ===== MOTOR (único) =====
  private final TalonFX m_motor = new TalonFX(constants.indexer.KRAKEN_ID, "RIO");

  // Controle de velocidade (closed-loop)
  private final VelocityVoltage m_velocityReq = new VelocityVoltage(0);

  public indexerSubsystem() {
    configureTopMotor();
    stopIndexer();
  }

  @Override
  public void periodic() {
    SmartDashboard.putNumber("Indexer/RPM", getTopRPM());
    SmartDashboard.putNumber("Indexer/TargetRPM", targetRPM);
  }

  /* ===================== API ===================== */

  /** Comanda o indexador em RPM */
  public void setIndexerRPM(double rpm) {
    targetRPM = rpm;
    double rps = rpm / 60.0; // RPM -> RPS
    m_motor.setControl(m_velocityReq.withVelocity(RotationsPerSecond.of(rps)));
  }

  /** Desliga */
  public void stopIndexer() {
    targetRPM = 0.0;
    m_motor.set(0.0);
  }

  /** RPM atual */
  public double getTopRPM() {
    var vel = m_motor.getRotorVelocity();
    vel.refresh();
    return vel.getValueAsDouble() * 60.0; // RPS -> RPM
  }

  /** Ajuste se o seu sensor for invertido (muitos são ativo-baixo) */
  private boolean opticalActive(DigitalInput s) {
    return !s.get(); // assume ativo-baixo
  }


  public void setManual(double speed) {
    m_motor.set(speed);
  }

  /* ===================== CONFIG ===================== */

  private void configureTopMotor() {
    TalonFXConfiguration cfg = new TalonFXConfiguration();

    cfg.MotorOutput.NeutralMode = NeutralModeValue.Coast;

    // Slot 0 – controle de velocidade
    Slot0Configs s0 = cfg.Slot0;
    s0.kS = 0.20;
    s0.kV = 0.12;
    s0.kA = 0.01;
    s0.kP = 0.15;
    s0.kI = 0.0;
    s0.kD = 0.0;

    StatusCode status = StatusCode.StatusCodeNotInitialized;
    for (int i = 0; i < 5; i++) {
      status = m_motor.getConfigurator().apply(cfg);
      if (status.isOK()) break;
    }

    if (!status.isOK()) {
      System.out.println("[INDEXER] Erro ao configurar TalonFX: " + status);
    }
  }
}
