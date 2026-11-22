// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.lib2202.command;

import org.wpilib.networktables.NetworkTableEntry;
import org.wpilib.command2.InstantCommand;

public class NT_Print extends InstantCommand {

  // Create new NT_Print command
  // To allow for Network table outputs during command groups (similar to the print command)
  public NT_Print(NetworkTableEntry entry, Object value) {

    entry.setValue(value);

  }
}
