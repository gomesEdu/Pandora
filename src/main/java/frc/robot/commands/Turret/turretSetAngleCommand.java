// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands.Turret;

import edu.wpi.first.wpilibj2.command.Command;

//import frc.robot.subsystems.turretSubsystem;

import frc.robot.subsystems.turretSubsystem;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class turretSetAngleCommand extends Command {
  /** Creates a new turretSetAngleCommand. */
  private final turretSubsystem m_TurretSubsystem;
  private final double m_targetAngle;

  public turretSetAngleCommand(turretSubsystem turretSubsystem, double turretAngle) {
    // Use addRequirements() here to declare subsystem dependencies.
    this.m_TurretSubsystem = turretSubsystem;
    this.m_targetAngle = turretAngle;
    addRequirements(m_TurretSubsystem);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
   // m_TurretSubsystem.setDesiredAngle(m_targetAngle);
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    m_TurretSubsystem.turretSetPosition(m_targetAngle);
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    System.out.println("ALGAE ARM Command END");
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return m_TurretSubsystem.isAtDesiredAngle();
  }
}
