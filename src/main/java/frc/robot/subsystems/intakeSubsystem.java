package frc.robot.subsystems;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.constants;

public class intakeSubsystem extends SubsystemBase {

  private final SparkFlex m_leftIntakeMotor =
      new SparkFlex(constants.intake.LEFT_VORTEX_ID, MotorType.kBrushless);

  private final SparkFlex m_rightIntakeMotor =
      new SparkFlex(constants.intake.RIGHT_VORTEX_ID, MotorType.kBrushless);

  private final RelativeEncoder m_encoder = m_leftIntakeMotor.getEncoder();

  private final SparkFlexConfig m_leftCfg = new SparkFlexConfig();
  private final SparkFlexConfig m_rightCfg = new SparkFlexConfig();

  private double lastSpeed = 0.0;
  private double lastVoltage = 0.0;

  public intakeSubsystem() {
    configureMotors();
    stopIntake();
  }

  @Override
  public void periodic() {
    SmartDashboard.putNumber("Intake/SpeedCmd", lastSpeed);
    SmartDashboard.putNumber("Intake/VoltageCmd", lastVoltage);
    SmartDashboard.putNumber("Intake/RPM", getRPM());
  }

  public void setSpeed(double speed) {
    lastSpeed = speed;
    lastVoltage = speed * 12.0;
    m_leftIntakeMotor.set(speed);
  }

  public void setVoltage(double volts) {
    lastVoltage = volts;
    lastSpeed = volts / 12.0;
    m_leftIntakeMotor.setVoltage(volts);
  }

  public void stopIntake() {
    lastSpeed = 0.0;
    lastVoltage = 0.0;
    m_leftIntakeMotor.set(0.0);
  }

  public double getRPM() {
    return m_encoder.getVelocity();
  }

  public void resetEncoder() {
    m_encoder.setPosition(0.0);
  }

  private void configureMotors() {
    m_leftCfg.encoder
        .positionConversionFactor(1.0)
        .velocityConversionFactor(1.0);

    m_leftCfg
        .idleMode(IdleMode.kCoast)
        .inverted(false)
        .smartCurrentLimit(60);

    m_leftIntakeMotor.configure(
        m_leftCfg,
        ResetMode.kResetSafeParameters,
        PersistMode.kNoPersistParameters
    );

    m_rightCfg
        .idleMode(IdleMode.kCoast)
        .smartCurrentLimit(60)
        .follow(m_leftIntakeMotor, true);

    m_rightIntakeMotor.configure(
        m_rightCfg,
        ResetMode.kResetSafeParameters,
        PersistMode.kNoPersistParameters
    );
  }
}