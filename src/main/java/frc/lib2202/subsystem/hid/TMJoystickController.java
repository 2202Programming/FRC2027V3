// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.
package frc.lib2202.subsystem.hid;

import java.util.Objects;

import org.wpilib.driverstation.DriverStation;
import org.wpilib.driverstation.GenericHID;
import org.wpilib.driverstation.HIDDevice;
import org.wpilib.driverstation.Joystick;
import org.wpilib.telemetry.TelemetryLoggable;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.util.UsageReporting;

/**
 * Extension of the Joystick class that adds support for additional buttons on
 * Thrustmaster T16000M
 *
 * @see Joystick
 */
public class TMJoystickController implements HIDDevice , TelemetryLoggable {
  //private static final double MAX_DEADBAND = Math.nextDown(1.0);

  /** The number of touchpads supported by this controller. */
  public static final int TOUCHPAD_COUNT = 0;

  /** Whether this controller supports main rumble motors. */
  public static final boolean SUPPORTS_RUMBLE = false;

  /** Whether this controller supports trigger rumble motors. */
  public static final boolean SUPPORTS_TRIGGER_RUMBLE = false;

  /** Whether this controller supports mono LED output. */
  public static final boolean SUPPORTS_MONO_LED = false;

  /** Whether this controller supports RGB LED output. */
  public static final boolean SUPPORTS_RGB_LED = false;

  /** Default X axis channel. */
  public static final byte kDefaultXChannel = 0;
  /** Default Y axis channel. */
  public static final byte kDefaultYChannel = 1;
  /** Default Z axis channel. */
  public static final byte kDefaultZChannel = 2;
  /** Default twist axis channel. */
  public static final byte kDefaultTwistChannel = 2;

  /** Default throttle axis channel. */
  public static final byte kDefaultThrottleChannel = 3;

  /** Represents an analog axis on a joystick. */
  public enum Axis {
    /** X axis. */
    X(0, "X"),
    /** Y axis. */
    Y(1, "Y"),
    /** Z axis. */
    Z(2, "Z"),
    /** Twist axis. */
    Twist(3, "Twist"),
    /** Throttle axis. */
    Throttle(4, "Throttle");

    /** AxisType value. */
    public final int value;
    private final String m_name;

    Axis(int value, String name) {
      this.value = value;
      m_name = name;
    }
    
    @Override
    public String toString() {
      return m_name;
    }
  }

  /** Represents a digital button on a joystick. */
  public enum Button {
    TriggerButton(1, "TriggerButton"), 
    UpTop(2, "UpTop"), 
    LeftTop(3,"LeftTop"),
    RightTop(4, "RightTop"),

    LeftOne(5, "LeftOne"), 
    LeftTwo(6, "LeftTwo"), 
    LeftThree(7, "LeftThree"),
    LeftFour(8, "LeftFour"), 
    LeftFive(9, "LeftFive"), 
    LeftSix(10, "LeftSix"),

    RightOne(11, "LeftOne"), 
    RightTwo(12, "LeftTwo"),
    RightThree(13, "LeftThree"),
    RightFour(14, "LeftFour"), 
    RightFive(15, "LeftFive"), 
    RightSix(16, "LeftSix");

    //TODO support coolieHat

    /** Button value. */
    public final int value;
    private final String m_name;

    Button(int value, String name) {
      this.value = value;
      m_name = name;
    }

    @Override
    public String toString() {
      return m_name;
    }
  }


  private final byte[] m_axes = new byte[Axis.values().length];
  private final GenericHID m_hid;

  /**
   * Construct an instance of a joystick.
   *
   * @param port The port index on the Driver Station that the joystick is plugged
   *             into.
   */
  public TMJoystickController(final int port) {
    this(DriverStation.getGenericHID(port));
  }

 public TMJoystickController(final GenericHID hid) {
    m_hid = Objects.requireNonNull(hid, "Provided HID object cannot be null");
    UsageReporting.reportUsage("HID", hid.getPort(), "TMJoystick");
  
    m_axes[Axis.X.value] = kDefaultXChannel;
    m_axes[Axis.Y.value] = kDefaultYChannel;
    m_axes[Axis.Z.value] = kDefaultZChannel;
    m_axes[Axis.Twist.value] = kDefaultTwistChannel;
    m_axes[Axis.Throttle.value] = kDefaultThrottleChannel;
  }

   /**
   * Get the underlying GenericHID object.
   *
   * @return the wrapped GenericHID object
   */
  @Override
  public GenericHID getHID() {
    return m_hid;
  }


  /**
   * Get the X value of the joystick which depends on the mapping of the joystick
   * connected to the
   * current port.
   *
   * @return The X value of the joystick.
   */
  public final double getX() {
    return m_hid.getRawAxis(m_axes[Axis.X.value]);
  }

  /**
   * Get the Y value of the joystick. This depends on the mapping of the joystick
   * connected to the
   * current port.
   *
   * @return The Y value of the joystick.
   */
  public final double getY() {
    return m_hid.getRawAxis(m_axes[Axis.Y.value]);
  }

  /**
   * Get the z position of the HID.
   *
   * @return the z position
   */
  public final double getZ() {
    return m_hid.getRawAxis(m_axes[Axis.Z.value]);
  }

  /**
   * Get the twist value of the current joystick. This depends on the mapping of
   * the joystick
   * connected to the current port.
   *
   * @return The Twist value of the joystick.
   */
  public final double getTwist() {
    return m_hid.getRawAxis(m_axes[Axis.Twist.value]);
  }

  /**
   * Get the throttle value of the current joystick. This depends on the mapping
   * of the joystick
   * connected to the current port.
   *
   * @return The Throttle value of the joystick.
   */
  public final double getThrottle() {
    return m_hid.getRawAxis(m_axes[Axis.Throttle.value]);
  }

  /**
   * Get the magnitude of the direction vector formed by the joystick's current
   * position relative to
   * its origin.
   *
   * @return The magnitude of the direction vector
   */
  public double getMagnitude() {
    return Math.hypot(getX(), getY());
  }

  /**
   * Get the direction of the vector formed by the joystick and its origin in
   * radians.
   *
   * @return The direction of the vector in radians
   */
  public double getDirectionRadians() {
    return Math.atan2(getX(), -getY());
  }

  /**
   * Get the direction of the vector formed by the joystick and its origin in
   * degrees.
   *
   * @return The direction of the vector in degrees
   */
  public double getDirectionDegrees() {
    return Math.toDegrees(getDirectionRadians());
  }

  /*---------------------- BUTTONS -------------------- */
  /**
   * Read the value of buttons on the ThrustMaster.
   *
   * @button the button to read the state of.
   * @return The state of the button.
   */
  public boolean getButton(Button button) {
    return m_hid.getRawButton(button.value);
  }

  // /**
  //  * Constructs an event instance around buttons digital signal.
  //  *
  //  * @param button the button to read the state of.
  //  * @param loop   the event loop instance to attach the event to.
  //  * @return an event instance representing the Sw11 button's digital signal
  //  *         attached to the given
  //  *         loop.
  //  */
  // public BooleanEvent Button(Button button, EventLoop loop) {
  //   return new BooleanEvent(loop, () -> getButton(button));
  // }

  /**
   * Whether the button was pressed since the last check.
   *
   * @return Whether the button was pressed since the last check.
   */
  public boolean getButtonPressed(Button button) {
    return m_hid.getRawButtonPressed(button.value);
  }

  /**
   * Whether the top button was released since the last check.
   *
   * @return Whether the button was released since the last check.
   */
  public boolean getButtonReleased(Button button) {
    return m_hid.getRawButtonReleased(button.value);
  }



  @Override
  public String getTelemetryType() {
    return "HID2202:ThrustMaster1600";
  } 

  @Override
  public void logTo(TelemetryTable table) {
    table.log("TriggerButton", getButton(Button.TriggerButton));
    table.log("UpTop", getButton(Button.UpTop));
    table.log("LeftTop", getButton(Button.LeftTop));
    table.log("RightTop", getButton(Button.RightTop));

    table.log("LeftOne", getButton(Button.LeftOne));
    table.log("LeftTwo", getButton(Button.LeftTwo));
    table.log("LeftThree", getButton(Button.LeftThree));
    table.log("LeftFour", getButton(Button.LeftFour));
    table.log("LeftFive", getButton(Button.LeftFive));
    table.log("LeftSix", getButton(Button.LeftSix));

    table.log("RightOne", getButton(Button.RightOne));
    table.log("RightTwo", getButton(Button.RightTwo));
    table.log("RightThree", getButton(Button.RightThree));
    table.log("RightFour", getButton(Button.RightFour));
    table.log("RightFive", getButton(Button.RightFive));
    table.log("RightSix", getButton(Button.RightSix));
  
  }

}
