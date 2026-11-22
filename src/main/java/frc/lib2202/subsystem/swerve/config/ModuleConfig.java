package frc.lib2202.subsystem.swerve.config;

import frc.lib2202.builder.ConstantHelper.CANDevice;

/*
 * 
 * Everything needed for a single Swerve Module
 * 
 */
public class ModuleConfig {
  // In order used by swerve module array
  public enum CornerID { FrontLeft(0), FrontRight(1), BackLeft(2), BackRight(3);
    private final int idx;
    private CornerID(int v) { idx = v;}
    public int getIdx() {return idx;}
  }

  public final CornerID id;

  // CAN ID for a swerve module
  public final CANDevice canDeviceDrive;
  public final CANDevice canDeviceAngle;
  public final CANDevice canDeviceCoder;
  
  // motor inversions, if needed use setInversions()
  public boolean kDriveMotorInvert = false;
  public boolean kAngleMotorInvert = false;
  public boolean kAngleCmdInvert = false;

  // wheel offsets for CANCoder
  public final double kAngleOffset;
  public double wheelFactor = 1.0;  //allow for a module specific wheel factor

  /**
   * CANModuleConfig - Stores one swerve module's cancoder and two motor CAN IDs
   * 
   */
  public ModuleConfig(CornerID id, CANDevice canDeviceDrive, CANDevice canDeviceAngle, CANDevice canDeviceCoder, double angleOffset) {
    this.id = id;
    this.canDeviceDrive = canDeviceDrive;
    this.canDeviceAngle = canDeviceAngle;
    this.canDeviceCoder = canDeviceCoder;
    this.kAngleOffset = angleOffset;
  }

  /**
   * Constructs a ModuleInversionSpecs
   *
   * @param kDriveMotorInvert drive motor invert boolean flag
   * @param kAngleMotorInvert angle motor invert boolean flag
   * @param kAngleCmdInvert   invert angle encoder
   */
  public ModuleConfig setInversions(boolean kDriveMotorInvert, boolean kAngleMotorInvert, boolean kAngleCmdInvert) {
    this.kDriveMotorInvert = kDriveMotorInvert;
    this.kAngleMotorInvert = kAngleMotorInvert;
    this.kAngleCmdInvert = kAngleCmdInvert;
    return this;
  }

  /**
   * Allow for correction on a module basis. this modules wheelDiameter is multiplied by this factor.
   * Used to modify the units conversion factor for position and velocity reads from the controller.
   * 
   * @param wheelFactor - factor to incrase or decrease nominal wheel diameter
   * @return  ModuleConf for chaining 
   */
  public ModuleConfig withWheelFactor(double wheelFactor){
    this.wheelFactor = wheelFactor;
    return this;
  }

}