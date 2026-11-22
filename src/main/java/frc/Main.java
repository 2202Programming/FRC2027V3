// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc;

import org.wpilib.framework.RobotBase;
import frc.lib2202.builder.Robot;

public final class Main {
  private Main() {
    // create robot specs for supported robots in this binary
    new frc.demos.boards.RobotSpec_BotOnBoard_SC1();
    
  }
  public static void main(String... args) {
    new Main();
    RobotBase.startRobot(Robot::new);
  }
}   
