// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands.Turret;

import edu.wpi.first.wpilibj2.command.Command;

//import frc.robot.subsystems.turretSubsystem;
import frc.robot.subsystems.turretSubsystem;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class turretRotationManual extends Command {
  private final turretSubsystem m_TurretSubsystem;
  private final double m_turretSpeed;
  /** Creates a new turretRotationManual. */
  public turretRotationManual(turretSubsystem turretSubsystem, double turretSpeed) {
    // Use addRequirements() here to declare subsystem dependencies.
    this.m_TurretSubsystem = turretSubsystem;
    this.m_turretSpeed = turretSpeed;
    addRequirements(m_TurretSubsystem);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {}

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    m_TurretSubsystem.turretBaseManualControl(m_turretSpeed);
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    m_TurretSubsystem.turretBaseManualControl(0.0);
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return false;
  }
}
