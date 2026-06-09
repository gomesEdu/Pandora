// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.



package frc.robot.commands.AutoCommands;

import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.robot.subsystems.intakeExtensionSubsystem;

public class AutoDesceIntakeExtension extends InstantCommand {
  private final intakeExtensionSubsystem subsystem;
   private final double speed;
  public AutoDesceIntakeExtension(intakeExtensionSubsystem subsystem, double speed) {
    this.subsystem = subsystem;
    this.speed = speed;
    addRequirements(subsystem);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
   subsystem.manualRaw(speed);
  }
}


 
