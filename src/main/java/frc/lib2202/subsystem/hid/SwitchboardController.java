/*----------------------------------------------------------------------------*/
/* Copyright (c) 2018-2019 FIRST. All Rights Reserved.                        */
/* Open Source Software - may be modified and shared by FRC teams. The code   */
/* must be accompanied by the FIRST BSD license file in the root directory of */
/* the project.                                                               */
/*----------------------------------------------------------------------------*/

package frc.lib2202.subsystem.hid;

import org.wpilib.telemetry.TelemetryLoggable;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.util.UsageReporting;

import java.util.Objects;

import org.wpilib.driverstation.DriverStation;
import org.wpilib.driverstation.GenericHID;
import org.wpilib.driverstation.HIDDevice;
import org.wpilib.event.BooleanEvent;
import org.wpilib.event.EventLoop;

/**
 * Add your docs here.
 */
public class SwitchboardController implements HIDDevice, TelemetryLoggable { // extends GenericHID {

  // systemcore doesn't allow extending GenericHID
  // new implementation uses encapsulation
  private final GenericHID m_hid;

  public enum SBButton {
    // Buttons
    // functional names
    DelayA(1), DelayB(2), DelayC(3),
    // Row1
    Sw11(1), Sw12(2), Sw13(3), Sw14(4), Sw15(5), Sw16(6),
    // Row2
    Sw21(7), Sw22(8), Sw23(9), Sw24(10), Sw25(11), Sw26(12);
    // Row3
    // cursed - Sw31(13), Sw32(14), Sw33(15), Sw34(16);

    @SuppressWarnings({ "MemberName", "PMD.SingularField" })
    public final int value;

    private SBButton(final int val) {
      value = val;
    }
  }
  
  /**
   * Construct an instance of a controller.
   *
   * @param port The port index on the Driver Station that the controller is plugged into.
   */
  public SwitchboardController(final int port) {
    this(DriverStation.getGenericHID(port));
  }

  /**
   * Construct an instance of a controller with a GenericHID object.
   *
   * @param hid The GenericHID object to use for this controller.
   */
  public SwitchboardController(final GenericHID hid) {
    m_hid = Objects.requireNonNull(hid, "Provided HID object cannot be null");
    UsageReporting.reportUsage("HID", hid.getPort(), "SwitchboardController");
  }

  /**
   * Read the value of Sw11 on the switchboard.
   *
   * @return The state of the button.
   */
  public boolean getSw11() {
    return m_hid.getRawButton(SBButton.Sw11.value);
  }

  /**
   * Read the value of Sw12 on the switchboard.
   *
   * @return The state of the button.
   */
  public boolean getSw12() {
    return m_hid.getRawButton(SBButton.Sw12.value);
  }

  /**
   * Read the value of Sw13 on the switchboard.
   *
   * @return The state of the button.
   */
  public boolean getSw13() {
    return m_hid.getRawButton(SBButton.Sw13.value);
  }

  /**
   * Read the value of Sw14 on the switchboard.
   *
   * @return The state of the button.
   */
  public boolean getSw14() {
    return m_hid.getRawButton(SBButton.Sw14.value);
  }

  /**
   * Read the value of Sw15 on the switchboard.
   *
   * @return The state of the button.
   */
  public boolean getSw15() {
    return m_hid.getRawButton(SBButton.Sw15.value);
  }

  /**
   * Read the value of Sw16 on the switchboard.
   *
   * @return The state of the button.
   */
  public boolean getSw16() {
    return m_hid.getRawButton(SBButton.Sw16.value);
  }

  /**
   * Read the value of Sw21 on the switchboard.
   *
   * @return The state of the button.
   */
  public boolean getSw21() {
    return m_hid.getRawButton(SBButton.Sw21.value);
  }

  /**
   * Read the value of Sw22 on the switchboard.
   *
   * @return The state of the button.
   */
  public boolean getSw22() {
    return m_hid.getRawButton(SBButton.Sw22.value);
  }

  /**
   * Read the value of Sw23 on the switchboard.
   *
   * @return The state of the button.
   */
  public boolean getSw23() {
    return m_hid.getRawButton(SBButton.Sw23.value);
  }

  /**
   * Read the value of Sw24 on the switchboard.
   *
   * @return The state of the button.
   */
  public boolean getSw24() {
    return m_hid.getRawButton(SBButton.Sw24.value);
  }

  /**
   * Read the value of Sw25 on the switchboard.
   *
   * @return The state of the button.
   */
  public boolean getSw25() {
    return m_hid.getRawButton(SBButton.Sw25.value);
  }

  /**
   * Read the value of Sw26 on the switchboard.
   *
   * @return The state of the button.
   */
  public boolean getSw26() {
    return m_hid.getRawButton(SBButton.Sw26.value);
  }

  /**
   * Constructs an event instance around Sw11's digital signal.
   *
   * @param loop the event loop instance to attach the event to.
   * @return an event instance representing the Sw11 button's digital signal
   *         attached to the given
   *         loop.
   */
  public BooleanEvent sw11(EventLoop loop) {
    return new BooleanEvent(loop, this::getSw11);
  }

  /**
   * Constructs an event instance around Sw12's digital signal.
   *
   * @param loop the event loop instance to attach the event to.
   * @return an event instance representing the Sw12 button's digital signal
   *         attached to the given
   *         loop.
   */
  public BooleanEvent sw12(EventLoop loop) {
    return new BooleanEvent(loop, this::getSw12);
  }

  /**
   * Constructs an event instance around Sw13's digital signal.
   *
   * @param loop the event loop instance to attach the event to.
   * @return an event instance representing the Sw13 button's digital signal
   *         attached to the given
   *         loop.
   */
  public BooleanEvent sw13(EventLoop loop) {
    return new BooleanEvent(loop, this::getSw13);
  }

  /**
   * Constructs an event instance around Sw14's digital signal.
   *
   * @param loop the event loop instance to attach the event to.
   * @return an event instance representing the Sw14 button's digital signal
   *         attached to the given
   *         loop.
   */
  public BooleanEvent sw14(EventLoop loop) {
    return new BooleanEvent(loop, this::getSw14);
  }

  /**
   * Constructs an event instance around Sw15's digital signal.
   *
   * @param loop the event loop instance to attach the event to.
   * @return an event instance representing the Sw15 button's digital signal
   *         attached to the given
   *         loop.
   */
  public BooleanEvent sw15(EventLoop loop) {
    return new BooleanEvent(loop, this::getSw15);
  }

  /**
   * Constructs an event instance around Sw16's digital signal.
   *
   * @param loop the event loop instance to attach the event to.
   * @return an event instance representing the Sw16 button's digital signal
   *         attached to the given
   *         loop.
   */
  public BooleanEvent sw16(EventLoop loop) {
    return new BooleanEvent(loop, this::getSw16);
  }

  /**
   * Constructs an event instance around Sw21's digital signal.
   *
   * @param loop the event loop instance to attach the event to.
   * @return an event instance representing the Sw21 button's digital signal
   *         attached to the given
   *         loop.
   */
  public BooleanEvent sw21(EventLoop loop) {
    return new BooleanEvent(loop, this::getSw21);
  }

  /**
   * Constructs an event instance around Sw22's digital signal.
   *
   * @param loop the event loop instance to attach the event to.
   * @return an event instance representing the Sw22 button's digital signal
   *         attached to the given
   *         loop.
   */
  public BooleanEvent sw22(EventLoop loop) {
    return new BooleanEvent(loop, this::getSw22);
  }

  /**
   * Constructs an event instance around Sw23's digital signal.
   *
   * @param loop the event loop instance to attach the event to.
   * @return an event instance representing the Sw23 button's digital signal
   *         attached to the given
   *         loop.
   */
  public BooleanEvent sw23(EventLoop loop) {
    return new BooleanEvent(loop, this::getSw23);
  }

  /**
   * Constructs an event instance around Sw24's digital signal.
   *
   * @param loop the event loop instance to attach the event to.
   * @return an event instance representing the Sw24 button's digital signal
   *         attached to the given
   *         loop.
   */
  public BooleanEvent sw24(EventLoop loop) {
    return new BooleanEvent(loop, this::getSw24);
  }

  /**
   * Constructs an event instance around Sw25's digital signal.
   *
   * @param loop the event loop instance to attach the event to.
   * @return an event instance representing the Sw25 button's digital signal
   *         attached to the given
   *         loop.
   */
  public BooleanEvent sw25(EventLoop loop) {
    return new BooleanEvent(loop, this::getSw25);
  }

  /**
   * Constructs an event instance around Sw26's digital signal.
   *
   * @param loop the event loop instance to attach the event to.
   * @return an event instance representing the Sw26 button's digital signal
   *         attached to the given
   *         loop.
   */
  public BooleanEvent sw26(EventLoop loop) {
    return new BooleanEvent(loop, this::getSw26);
  }

  public double getRawAxis(int axis) {
    return 0;
  }

  @Override
  public String getTelemetryType() {
    return "HID:Switchboard2202";
  }

  @Override
  public void logTo(TelemetryTable table) {

    table.log("Sw11", getSw11());
    table.log("Sw12", getSw12());
    table.log("Sw13", getSw13());
    table.log("Sw14", getSw14());
    table.log("Sw15", getSw15());
    table.log("Sw16", getSw16());
    table.log("Sw21", getSw21());
    table.log("Sw22", getSw22());
    table.log("Sw23", getSw23());
    table.log("Sw24", getSw24());
    table.log("Sw25", getSw25());
    table.log("Sw26", getSw26());
  }

  @Override
  public GenericHID getHID() {
    return m_hid;
  }

}
