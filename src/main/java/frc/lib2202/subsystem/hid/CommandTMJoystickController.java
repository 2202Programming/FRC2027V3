package frc.lib2202.subsystem.hid;

import java.util.Objects;

import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.button.CommandGenericHID;
import org.wpilib.command2.button.Trigger;
import org.wpilib.event.EventLoop;

//import frc.lib2202.subsystem.hid.TMJoystickController.Button;

@SuppressWarnings("MethodName")
public class CommandTMJoystickController {
    
/**
 * 
 *  Manually generated.  
 * TODO: define JSON spec and auto generate with wpilib tooling to support V2 & V3
 */

  private final CommandGenericHID m_hid;
  private final TMJoystickController m_controller;

  /**
   * Construct an instance of a controller.
   *
   * @param port The port index on the Driver Station that the controller is plugged into.
   */
  public CommandTMJoystickController(int port) {
    m_hid = CommandGenericHID.getCommandGenericHID(port);
    m_controller = new TMJoystickController(m_hid.getHID());
  }

  /**
   * Construct an instance of a controller with a XboxController object.
   *
   * @param controller The XboxController object to use for this controller.
   */
  public CommandTMJoystickController(TMJoystickController controller) {
    m_controller = Objects.requireNonNull(controller, "Provided TMJoystickController cannot be null");
    m_hid = new CommandGenericHID(m_controller.getHID());
  }

  /**
   * Get the underlying CommandGenericHID object.
   *
   * @return the wrapped CommandGenericHID object
   */
  public CommandGenericHID getHID() {
    return m_hid;
  }

  /**
   * Get the wrapped controller object.
   *
   * @return the wrapped controller object
   */
  public TMJoystickController getController() {
    return m_controller;
  }

  /**
   * Constructs an event instance around this button's digital signal.
   *
   * @param button the button
   * @return an event instance representing the button's digital signal attached to the {@link
   *     CommandScheduler#getDefaultButtonLoop() default scheduler button loop}.
   * @see #button(TMJoystickController.Button, EventLoop)
   */
  public Trigger button(TMJoystickController.Button button) {
    return button(button, CommandScheduler.getInstance().getDefaultButtonLoop());
  }

  /**
   * Constructs an event instance around this button's digital signal.
   *
   * @param button the button
   * @param loop the event loop instance to attach the event to.
   * @return an event instance representing the button's digital signal attached to the given loop.
   */
  public Trigger button(TMJoystickController.Button button, EventLoop loop) {
    return m_hid.button(button.value, loop);
  }

  
  /*  Pattern for button wraps */
  public Trigger TriggerButton() {
    return TriggerButton(CommandScheduler.getInstance().getDefaultButtonLoop());
  }

  public Trigger TriggerButton(EventLoop loop) {
    return button(TMJoystickController.Button.TriggerButton, loop);
  }


  public Trigger UpTop() {
    return UpTop(CommandScheduler.getInstance().getDefaultButtonLoop());
  }
 public Trigger UpTop(EventLoop loop) {
    return button(TMJoystickController.Button.UpTop, loop);
  }

    //TODO: add owther buttons in the enum - or be lazy and wait for generated code


  /**
   * Constructs a Trigger instance that is true when the axis value is less than {@code threshold},
   * attached to {@link CommandScheduler#getDefaultButtonLoop() the default command scheduler button
   * loop}.
   *
   * @param axis The axis to read
   * @param threshold The value below which this trigger should return true.
   * @return a Trigger instance that is true when the axis value is less than the provided
   *     threshold.
   */
  public Trigger axisLessThan(TMJoystickController.Axis axis, double threshold) {
    return m_hid.axisLessThan(axis.value, threshold);
  }

  /**
   * Constructs a Trigger instance that is true when the axis value is less than {@code threshold},
   * attached to the given loop.
   *
   * @param axis The axis to read
   * @param threshold The value below which this trigger should return true.
   * @param loop the event loop instance to attach the trigger to
   * @return a Trigger instance that is true when the axis value is less than the provided
   *     threshold.
   */
  public Trigger axisLessThan(
      TMJoystickController.Axis axis, double threshold, EventLoop loop) {
    return m_hid.axisLessThan(axis.value, threshold, loop);
  }

  /**
   * Constructs a Trigger instance that is true when the axis value is less than {@code threshold},
   * attached to {@link CommandScheduler#getDefaultButtonLoop() the default command scheduler button
   * loop}.
   *
   * @param axis The axis to read
   * @param threshold The value above which this trigger should return true.
   * @return a Trigger instance that is true when the axis value is greater than the provided
   *     threshold.
   */
  public Trigger axisGreaterThan(TMJoystickController.Axis axis, double threshold) {
    return m_hid.axisGreaterThan(axis.value, threshold);
  }

  /**
   * Constructs a Trigger instance that is true when the axis value is greater than {@code
   * threshold}, attached to the given loop.
   *
   * @param axis The axis to read
   * @param threshold The value above which this trigger should return true.
   * @param loop the event loop instance to attach the trigger to.
   * @return a Trigger instance that is true when the axis value is greater than the provided
   *     threshold.
   */
  public Trigger axisGreaterThan(
      TMJoystickController.Axis axis, double threshold, EventLoop loop) {
    return m_hid.axisGreaterThan(axis.value, threshold, loop);
  }

  /**
   * Constructs a Trigger instance that is true when the axis magnitude value is greater than {@code
   * threshold}, attached to the given loop.
   *
   * @param axis The axis to read
   * @param threshold The value above which this trigger should return true.
   * @param loop the event loop instance to attach the trigger to.
   * @return a Trigger instance that is true when the axis magnitude value is greater than the
   *     provided threshold.
   */
  public Trigger axisMagnitudeGreaterThan(
      TMJoystickController.Axis axis, double threshold, EventLoop loop) {
    return m_hid.axisMagnitudeGreaterThan(axis.value, threshold, loop);
  }

  /**
   * Constructs a Trigger instance that is true when the axis magnitude value is greater than {@code
   * threshold}, attached to {@link CommandScheduler#getDefaultButtonLoop() the default command
   * scheduler button loop}.
   *
   * @param axis The axis to read
   * @param threshold The value above which this trigger should return true.
   * @return a Trigger instance that is true when the deadbanded axis value is active (non-zero).
   */
  public Trigger axisMagnitudeGreaterThan(TMJoystickController.Axis axis, double threshold) {
    return m_hid.axisMagnitudeGreaterThan(axis.value, threshold);
  }

  /**
   * Get the value of the axis.
   *
   * @param axis The axis to read
   * @return The value of the axis.
   */
  public double getAxis(TMJoystickController.Axis axis) {
    return m_hid.getRawAxis(axis.value);
  }

  public double getX() {
    return m_controller.getX();
  }

  public double getY() {
    return m_controller.getY();
  }

  public double getZ() {
    return m_controller.getZ();
  }

  public double getTwist() {
    return m_controller.getTwist();
  }

  /**
   * Get the Left Trigger value of the controller.
   *
   * @return The axis value.
   */
  public double getThrottle() {
    return m_controller.getThrottle();
  }


}
