// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.lib2202.command3;

import org.wpilib.networktables.NetworkTableEntry;
import org.wpilib.command3.Command;

//TODO: idiom changed, setup a cmdv3 static helper class for this kind of stuff

public class NT_Print {

  // Create new NT_Print command
  // To allow for Network table outputs during command groups (similar to the print command)
  public static Command NT_PrintCmd(NetworkTableEntry entry, Object value) {
    return Command.noRequirements(_ -> {
      entry.setValue(value);
    }).named("NT_write:" + entry.getName() );
  }
}





