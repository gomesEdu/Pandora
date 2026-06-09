package frc.robot.subsystems;

import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.constants;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.OpenLoopRampsConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

public class intakeExtensionSubsystem extends SubsystemBase {

  private final TalonFX m_extensionMotor =
      new TalonFX(constants.intakeExtension.KRAKEN_ID, "RIO");

  private final DigitalInput m_extendedSwitch =
      new DigitalInput(constants.intakeExtension.MAGNET_EXTENDED_DIO);

  public intakeExtensionSubsystem() {
    krakenConfig();
    stop();
  }

  @Override
  public void periodic() {
    SmartDashboard.putBoolean("IntakeArm/Extended", isExtended());
  }

  public void manual(double speed) {
    double s = speed;

    // Ajuste este sinal conforme o sentido real do seu mecanismo:
    // aqui estou assumindo que velocidade positiva estende o intake
    if (s > 0 && isExtended()) {
      s = 0.0;
    }

    m_extensionMotor.set(s);
  }

  public void manualRaw(double speed) {
    m_extensionMotor.set(speed);
  }

  public void stop() {
    m_extensionMotor.set(0.0);
  }

  private boolean pressed(DigitalInput sw) {
    return !sw.get(); // ativo-baixo
  }

  public boolean isExtended() {
    return pressed(m_extendedSwitch);
  }

  private void krakenConfig() {
    TalonFXConfiguration cfg = new TalonFXConfiguration();

    // Brake para "segurar" quando parar
    cfg.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    cfg.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;

    OpenLoopRampsConfigs ramps = cfg.OpenLoopRamps;
    ramps.DutyCycleOpenLoopRampPeriod = 0.25;

    StatusCode status = StatusCode.StatusCodeNotInitialized;
    for (int i = 0; i < 5; i++) {
      status = m_extensionMotor.getConfigurator().apply(cfg);
      if (status.isOK()) break;
    }

    if (!status.isOK()) {
      System.out.println("Could not configure intake arm TalonFX. Error: " + status);
    }
  }
}