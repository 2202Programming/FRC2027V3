// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.lib2202.builder;

import org.wpilib.tunable.Selectable;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.driverstation.internal.DriverStationBackend;

/**
 * This class handles the initialization of the selected robot. Selection is based on
 * the serial number read off the RoboRio.  Set up all the potential RobotSpec_<botName>
 * files in Main.java.  Each RobotSpec contains all the data for that robot and
 * the list of sub-systems and commands that will be constructed AFTER the 
 * needed spec is identified by the RIO serial number.
 */
public class RobotContainer {
  public String LIB2202_VERSION = "2.0.0 systemCore_cmd3";   // version systemcore

  static RobotContainer rc;   //singleton

  //selected config (list of sub-systems) identified by RIO serial number
  final MechanismConfig m_MechanismConfig;
  final Selectable<Command> m_autoChooser;
  
  // Static API for accessing the robot's sub-systems.

  // The following methods are unchecked, but the SystemConfig class does
  // check the types internally.

  /** Use the string name when there are multiple instances of a Mechanism,
   * for example, having multiple limelights or odometry estimators.
  */
  @SuppressWarnings("unchecked")
  public static <T> T getMechanism(String name) {
    return (T) rc.m_MechanismConfig.getMechanism(name);
  }

  @SuppressWarnings("unchecked")
  public static <T extends Mechanism> T getMechanismOrNull(String name) {
    return (T) rc.m_MechanismConfig.getObjectOrNull(name);
  }

  // Use this when there is only one instance of the Mechanism - preferred
  @SuppressWarnings("unchecked")
  public static <T extends Mechanism> T getMechanism(Class<T> clz) {
    return (T) rc.m_MechanismConfig.getMechanism(clz);
  }

  // Use this when there is only one instance of the Mechanism and can deal with
  // nulls in the context. It bypasses NPE checks, so you can handle configurations
  // that may not have the requested Mechanism.
  @SuppressWarnings("unchecked")
  public static <T extends Mechanism> T getMechanismOrNull(Class<T> clz) {
    return (T) rc.m_MechanismConfig.getObjectOrNull(clz.getSimpleName());
  }

  // Use this form when the RobotContainer object is NOT a Mechanism but some
  // other type of object.
  @SuppressWarnings("unchecked")
  public static <T> T getObject(String name) {
    return (T) rc.m_MechanismConfig.getObject(name);
  }

  // Use this form when the RobotContainer object is NOT a Mechanism, and you can
  // deal with nulls.
  @SuppressWarnings("unchecked")
  public static <T> T getObjectOrNull(String name) {
    return (T) rc.m_MechanismConfig.getObjectOrNull(name);
  }

  public static boolean hasMechanism(Class<? extends Mechanism> clz) {
    return rc.m_MechanismConfig.hasMechanism(clz);
  }

  public static IRobotSpec getRobotSpecs() {
    return rc.m_MechanismConfig.getRobotSpec();
  }

  public static String getRobotName() {
    return rc.m_MechanismConfig.m_robot_name;
  }

  /**
   * The container for the robot.
   * 
   * You likely shouldn't need to edit this file.  
   */
  public RobotContainer() {
    System.out.println("***Running lib2202 version "+ LIB2202_VERSION + " ***");
    RobotContainer.rc = this;
    // use serial number to set the proper config, use env or static set in Main.java
    // For sim debug, set in Debug:main powershell:   $env:serialnum ='123412341234'   
    String serialnum =  System.getenv("serialnum");
    m_MechanismConfig = MechanismConfig.SetConfig(serialnum);
    IRobotSpec spec = getRobotSpecs();

    // Copy deploy files to root if required
    String deploy_dir = spec.getDeployDirectory();
    if (deploy_dir != null) {
      Robot.copyFiles(deploy_dir);
    }

    MechanismConfig.constructAll();
    // Quiet some of the noise
    DriverStationBackend.silenceJoystickConnectionAlert(true);
    
    // continue with rest of the robot initialization
    spec.setBindings();
    spec.setupRegisteredCommands();
    m_autoChooser = spec.getChooser();
    spec.setDefaultCommands();
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    return (m_autoChooser != null) ? m_autoChooser.getSelected() :  null;
  }

}