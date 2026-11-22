package frc.lib2202.builder;

import java.lang.reflect.InvocationTargetException;

import org.wpilib.hardware.bus.CANPort;
import org.wpilib.hardware.bus.I2C;

public class ConstantHelper {
 
    // Helper classes for Constants to make sure all information needed is configured.

  // Systemcore CAN device must have both port and id
  public static final class CANDevice {
    public final CANPort canPort;
    public final int canID;

    public CANDevice(CANPort p, int id) {
      canPort = p;
      canID = id;
    }
    public String toString(){
      return "CANDevice("+ canPort + "," + canID  + ")";
    }
  }

  // Smart IO used for PWM, AnalogIn, DigitalIO, QuadEncoders
  // there are up to six ports
  public static final class SmartIO<T> {
    final int channel;
    final Class<T> type;
    private T device = null;

    public SmartIO(Class<T> type, int channel) {
      if (channel < 0 || channel > 5) {
        throw new RuntimeException("SmartIO channel out of range, must be in range 0..5");
      }
      this.channel = channel;
      this.type = type;
    }

    public T initialize() {
      if (device == null) {
        try {
          // construct the device
          device = type.getConstructor(int.class).newInstance(channel);
        } catch (InstantiationException | IllegalAccessException | IllegalArgumentException
            | InvocationTargetException | NoSuchMethodException e) {
          e.printStackTrace();
          throw new RuntimeException("Couldn't find " + type.getTypeName() + "(int id) constructor.\n" +
              "Excution ending.");
        }
      }
      return device;
    }
  }


   // Systemcore I2C device must have both port and id
  public static final class I2CDevice {
    final I2C.Port port;
    final int address;
    I2C device;

    public I2CDevice(I2C.Port p, int address) {
      port = p;
      this.address = address;
    }

    // defer construction until initialize() is called in subsystem
    public I2C initialize() {
      if (device == null) {
          device = new I2C(port, address);        
      }
      return device;
    }
  }



}
