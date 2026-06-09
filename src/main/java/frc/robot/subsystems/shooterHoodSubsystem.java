package frc.robot.subsystems;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.constants;

public class shooterHoodSubsystem extends SubsystemBase {

  private final SparkMax m_left =
      new SparkMax(constants.shooterHood.NEO_550_LEFT_ID, MotorType.kBrushless);

  private final SparkMax m_right =
      new SparkMax(constants.shooterHood.NEO_550_RIGHT_ID, MotorType.kBrushless);

  private final RelativeEncoder m_leftEnc = m_left.getEncoder();
  private final RelativeEncoder m_rightEnc = m_right.getEncoder();

  private final SparkMaxConfig m_leftCfg = new SparkMaxConfig();
  private final SparkMaxConfig m_rightCfg = new SparkMaxConfig();

  public shooterHoodSubsystem() {
    configureMotors();
    stopHood();
  }

  @Override
  public void periodic() {
    SmartDashboard.putNumber("Hood/Left RPM", m_leftEnc.getVelocity());
    SmartDashboard.putNumber("Hood/Right RPM", m_rightEnc.getVelocity());
  }

  /** Controle manual: speed [-1..1] */
  public void setHoodSpeed(double speed) {
    m_left.set(speed); // o right segue via config
  }

  public void stopHood() {
    m_left.set(0.0);
    // se follower estiver ativo, não precisa setar o right, mas não faz mal:
    m_right.set(0.0);
  }

  private void configureMotors() {
    // Config base
    m_leftCfg
      .idleMode(IdleMode.kBrake)
      .inverted(false);

    // Right segue Left (SEM ESPELHAMENTO)
    // Se seu direito girar ao contrário, troque para true.
    m_rightCfg.follow(m_left, true);

    // Aplica
    m_left.configure(m_leftCfg, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters);
    m_right.configure(m_rightCfg, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters);
  }
}
