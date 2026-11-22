package frc.lib2202.util;

import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.hardware.bus.I2C;

import frc.lib2202.builder.ConstantHelper.I2CDevice;

public class I2CMux {
  // address of mux
  private final int address;

  // the i2c bus
  private final I2C i2c;

  // buffer space
  private byte[] buffer = new byte[1];

/**
   * Constructs the multiplexer with a custom address
   * 
   * @param address The address of the bus
   */
  public I2CMux(I2CDevice dev_spec) {
    i2c = dev_spec.initialize(); 
    address = i2c.getDeviceAddress();
  }


  /**
   * Read list of enabled buses from the device.
   *
   * @return bit field of enabled buses
   */
  public int enabledBuses() {
    i2c.readOnly(buffer, 1);
    return buffer[0];
  }

  /**
   * Set the list of enabled buses
   *
   * @param buses list of buses to enable
   */
  public void setEnabledBuses(int... buses) {
    int writeValue = 0;
    for (int b : buses) {
      if (b >= availableBuses() || b < 0) {
        DriverStationErrors.reportError("Invalid bus enabled on I2C Mux: " + b, true);
      } else {
        writeValue |= 1 << b;
      }
    }
    i2c.write(address, writeValue);
  }

  /**
   * Number of available buses
   *
   * @return number of available buses
   */  
  public int availableBuses() {
    return 8;
  }
}