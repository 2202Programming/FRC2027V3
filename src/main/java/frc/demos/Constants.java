package frc.demos;

import org.wpilib.hardware.bus.CANPort;
import org.wpilib.hardware.bus.I2C;
import org.wpilib.hardware.discrete.AnalogInput;
import org.wpilib.hardware.discrete.DigitalInput;
import org.wpilib.hardware.discrete.DigitalOutput;
import org.wpilib.hardware.discrete.PWM;

// these helpers ensure ports and ids are given for SystemCore devices
import frc.lib2202.builder.ConstantHelper.CANDevice;
import frc.lib2202.builder.ConstantHelper.I2CDevice;
import frc.lib2202.builder.ConstantHelper.SmartIO;

//import org.wpilib.hardware.led.AddressableLED;  // use for blinky lights

/**
 * The Constants class provides a convenient place to hold robot-wide
 * constants. This class should not be used for any other purpose. All constants
 * should be declared globally (i.e. public static). Do not put anything 
 * functional in this class that would break deferred construction used in 
 * spec files.
 * <p>
 * Example, contruction for SmartIO is deferred until initialize() is called,
 * which should be done in the owning subysystem. 
 * 
 * <p>
 * It is advised to statically import this class (or one of its inner classes)
 * wherever the constants are needed, to reduce verbosity.
 */
public final class Constants {

  
  /**
   * CAN buses
   * 
   * Please keep grouped by bus and in order ID order
   * 
   */
  // bus s0
  public static final CANDevice ROBORIO = new CANDevice(CANPort.CAN_S0, 0);
  public static final CANDevice PDP = new CANDevice(CANPort.CAN_S0, 1);
  public static final CANDevice PMC1 = new CANDevice(CANPort.CAN_S0, 2);

  // bus s1
  public static final CANDevice PIGEON_IMU = new CANDevice(CANPort.CAN_S1, 60);

  // bus s2

  // bus s3

  // bus s4

  // SmartIO ports - use SmartIO.initialize() to construct and get the underlying device
  public final SmartIO<DigitalInput> ExampleLightGate = new SmartIO<>(DigitalInput.class, 0);
  public final SmartIO<AnalogInput> ExampleDistancePot = new SmartIO<>(AnalogInput.class, 1);
  public final SmartIO<PWM> ExamplePWMServo = new SmartIO<>(PWM.class, 2);
  public final SmartIO<DigitalOutput> ExampleDigitalOut = new SmartIO<>(DigitalOutput.class, 3);

  // I2C
  public final I2CDevice ExampleI2C = new I2CDevice(I2C.Port.PORT_0, 0x1C);
  
}