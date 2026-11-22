/*----------------------------------------------------------------------------*/
/* Copyright (c) 2019 FIRST. All Rights Reserved.                             */
/* Open Source Software - may be modified and shared by FRC teams. The code   */
/* must be accompanied by the FIRST BSD license file in the root directory of */
/* the project.                                                               */
/*----------------------------------------------------------------------------*/

package frc.lib2202.subsystem.hid;

import java.lang.reflect.Constructor;
import java.lang.reflect.InvocationTargetException;
import java.lang.reflect.Method;
import java.util.function.DoubleSupplier;

import org.wpilib.command2.SubsystemBase;
import org.wpilib.command2.button.CommandDualSenseController;
import org.wpilib.command2.button.CommandDualSenseEdgeController;
import org.wpilib.command2.button.CommandDualShock4Controller;
import org.wpilib.command2.button.CommandGameCubeController;
import org.wpilib.command2.button.CommandGenericHID;
import org.wpilib.command2.button.CommandNiDsPS4Controller; //was CommandPS4Controller;
import org.wpilib.command2.button.CommandSteamController;
import org.wpilib.command2.button.CommandSwitch2ProController;
import org.wpilib.command2.button.CommandXboxController;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.GenericHID;
import org.wpilib.driverstation.GenericHID.HIDType;
import org.wpilib.driverstation.GenericHID.RumbleType;
import org.wpilib.driverstation.NiDsPS4Controller;
import org.wpilib.driverstation.XboxController;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.math.filter.SlewRateLimiter;

import frc.lib2202.command.WatcherCmd;
import frc.lib2202.subsystem.UX.TrimTables.Trim;
import frc.lib2202.subsystem.hid.SwitchboardController.SBButton;

/**
 * HID_Subsystem - Human Input Device
 * 
 * Use this class bind devices to meaningful functions.
 * 
 * Add any needed member functions to the DriverControls interface and then add
 * to any implementations. This way they can work with different controller
 * setup. It will also make it easy to switch to a different Joystick.
 * 
 * Shouldn't need to make this subsystem a requirement for any command, just
 * reference it. This class is intended to run in the periodic(). It should be
 * run first by being first on the list.
 * 
 * XBox stick signs:
 * Y stick forward is -1.0, backward is 1.0.
 * X stick left is -1.0, right is 1.0.
 * 
 * Conventions used robot body axis:
 * Arcade
 * Y stick forward creates positive velocity, robot moves forward.
 * X stick left create positive angular velocity, robots rotates
 * counter-clockwise.
 * 
 * Tank
 * Y stick forward will be positive creates positive velocity for that side.
 * 
 */
public class HID_Subsystem extends SubsystemBase {
  // our Named controller position
  public enum Id {
    Driver(0), Operator(1), SwitchBoard(2);

    public final int port;

    Id(int port) {
      this.port = port;
    }
  }

  public class HIDInfo<T, T2> {
    final int port;
    final String typeName;
    final HIDType devtype;
    
    boolean connected;
    T cmdController; // no base class or interface, hence the hoops
    Class<?> cmdControllerClz;
    T2 controller;
    Class<?> controllerClz;
    CommandGenericHID commandGenericHID;
    GenericHID genericHID; // need this for rawaxis

    private HIDInfo(int port) {
      this.port = port;
      typeName = DriverStationBackend.getJoystickName(port);
      devtype = HIDType.of(DriverStationBackend.getJoystickGamepadType(port));
      isConnected();
      controller_factory();
    }

    @SuppressWarnings("unchecked")
    void controller_factory() {
      T ctlr = null;
      switch (this.devtype) {
        case GAMECUBE:
          ctlr = (T) new CommandGameCubeController(port);
          break;
        case PS3:
          break;
        case PS4:
          ctlr = (T) new CommandDualShock4Controller(port);
          break;
        case PS5:
          ctlr = (typeName.equals("DualSenseEdge")) ? (T) new CommandDualSenseEdgeController(port)
              : (T) new CommandDualSenseController(port);
          break;
        case STEAM:
          ctlr = (T) new CommandSteamController(port);
          break;
        case SWITCH_JOYCON_LEFT:
          break;
        case SWITCH_JOYCON_PAIR:
          break;
        case SWITCH_JOYCON_RIGHT:
          break;
        case SWITCH_PRO:
          ctlr = (T) new CommandSwitch2ProController(port);
          break;
        case UNKNOWN:
          break;
        case STANDARD:
        case XBOX_360:
        case XBOX_ONE:
        default:
          ctlr = (T) new CommandXboxController(port);
          break;
      }
      if (ctlr == null) {
        ctlr = create_hid_device();
      }
      
      init(ctlr);
    }

    @SuppressWarnings("unchecked")
    private void init(T cmdCtlr) {
      cmdController = (T) cmdCtlr;
      cmdControllerClz = cmdController.getClass();
      controller = (T2) lookup(cmdControllerClz, "getController", cmdCtlr);
      controllerClz = controller.getClass();
      genericHID = (GenericHID) lookup(controllerClz, "getHID", controller);
      commandGenericHID = (CommandGenericHID) lookup(cmdControllerClz, "getHID", cmdController);    
    }

    @SuppressWarnings("unchecked")
    public HIDInfo(Class<?> cmdCtlrClz, int port) {
      Constructor<?> ctor;
      this.port = port;
      typeName = DriverStationBackend.getJoystickName(port);
      devtype = HIDType.of(DriverStationBackend.getJoystickGamepadType(port));
      isConnected();

      cmdControllerClz = cmdCtlrClz;
      T cmdCtrl = null;
      try {
        ctor = cmdCtlrClz.getDeclaredConstructor(int.class);
        cmdCtrl = (T) ctor.newInstance(port);
      } catch (NoSuchMethodException | InstantiationException | IllegalAccessException | IllegalArgumentException
          | InvocationTargetException e) {
        DriverStationErrors.reportError("HID_Subsystem couldn't create given Command<" + typeName + "> Controller: " +
            cmdCtlrClz.getCanonicalName() +
            " on port=" + port, true);
      }
      if (cmdCtrl == null) {
        // try old way
        cmdCtrl = create_hid_device();
      }
      init(cmdCtrl);
    }

    @SuppressWarnings("unchecked")
    T create_hid_device() {
      T cmdCtlr;
      // either return xbox or thrustmaster controller based on what the DS finds
      if (devtype.value == 20) {
        cmdCtlr = (T) new CommandTMJoystickController(port);
      } else if (devtype.value == 21) {
        cmdCtlr = (T) new CommandNiDsPS4Controller(port);
      }
      // otherwise use xbox
      cmdCtlr = (T) new CommandXboxController(port);
      return cmdCtlr;
    }

    // use reflection to get a no-args method and then get the object supplied by that method
    // returns null for object if method isn't found
    private Object lookup(Class<?> clz, String cmd, Object target) {
      Method method;
      Object obj = null;
      try {
        method = clz.getMethod(cmd);
      } catch (NoSuchMethodException e) {
        return obj;
      }

      try {
        obj = method.invoke(target);
      } catch (IllegalAccessException | InvocationTargetException e) {
        DriverStationErrors.reportError(
          "HID_Subsystem.HIDInfo.lookup: could not get invoke " + method.toString() + "\n" +
          "on "+ target.toString() + " for "+ clz.getName() +" - check joystick type", true);
      }
      return obj;
    }

    public boolean isConnected() {
      connected = DriverStationBackend.isJoystickConnected(port);
      return connected;
    }
    @SuppressWarnings("unchecked")
    public T2 getController() {
      return (T2) controllerClz.cast(this.controller);
    }

    @SuppressWarnings("unchecked")
    public T getCommandController() {
      return (T) cmdControllerClz.cast(this.cmdController);
    }

    public CommandGenericHID getCommandGenericHID() {
      return commandGenericHID;
    }

    public GenericHID getHID() {
      return genericHID;
    }

  }

  // use device type to get the needed double suppliers
  class AnalogSuppliers {
    public DoubleSupplier getX;
    public DoubleSupplier getY;
    public DoubleSupplier getRot;

    @SuppressWarnings("rawtypes")
    AnalogSuppliers(HIDInfo info) {
      Class<?> device = info.controllerClz;

      if (device == TMJoystickController.class) {
        TMJoystickController joystick = (TMJoystickController) info.controller;
        getX = joystick::getX;
        getY = joystick::getY;
        getRot = joystick::getTwist;
      } else if (device == CommandNiDsPS4Controller.class) {
        NiDsPS4Controller xb = (NiDsPS4Controller) info.controller;
        getX = xb::getRightY; // X robot is Y axis on Joystick
        getY = xb::getRightX; // Y robot is X axis on Joystick
        getRot = xb::getLeftX;
      } else if (device == XboxController.class) {
        XboxController xb = (XboxController) info.controller;
        getX = xb::getRightY; // X robot is Y axis on Joystick
        getY = xb::getRightX; // Y robot is X axis on Joystick
        getRot = xb::getLeftX;
      } else {
        // repeat xbox setting so we have something, but report unknown type.
        DriverStationErrors.reportError("Driver controller type unknown, treating as xbox", false);
        XboxController xb = (XboxController) info.controller;
        getX = xb::getRightY; // X robot is Y axis on Joystick
        getY = xb::getRightX; // Y robot is X axis on Joystick
        getRot = xb::getLeftX;
      }
    }
  }

  /**
   * Creates a new HID_Subsystem.
   */
  @SuppressWarnings("rawtypes")
  final HIDInfo driver;
  @SuppressWarnings("rawtypes")
  final HIDInfo operator;
  @SuppressWarnings("rawtypes")
  final HIDInfo switchBoard;

  // unshaped double suppliers - use for aborts...
  final AnalogSuppliers _driver;
  final AnalogSuppliers _operator;
  // no analog

  // Buttons onStartup - in case you want to do something based on controls
  // being held at power up or on switchboard.
  long initDriverButtons;
  long initAssistentButtons;
  long initSwitchBoardButtons;

  // boolean limitRotation = true;
  // Scale back the sticks for precision control
  double scale_xy = 1.0;
  double scale_rot = 1.0;

  // XYRot / Swerve (field or robot relative)
  final ExpoShaper velXShaper; // left/right
  final ExpoShaper velYShaper; // forward/backward
  final ExpoShaper swRotShaper; // rotation for XYRot

  // Expose expo control so driver can persistently tweek their settings
  final Trim xExpoTrim, yExpoTrim, rotExpoTrim, dzTrim;
  final Trim xSlewTrim, ySlewTrim, rotSlewTrim;

  // Handle Slewrate limits here too
  // Slew rate limiters to make joystick inputs more gentle
  // SRL in wpilib don't allow for changing rates ie tuning... new objects are
  // needed
  SlewRateLimiter xspeedLimiter; // = new SlewRateLimiter(3); // [m/s2]
  SlewRateLimiter yspeedLimiter; // = new SlewRateLimiter(3); // [m/s2]
  SlewRateLimiter rotLimiter; // = new SlewRateLimiter(90.0/DEGperRAD); // [rad/s2]

  // values updated each frame
  double vel, z_rot; // arcade
  double velLeft, velRight; // tank
  double velX, velY, xyRot; // XTRot
  double deadzone;

  // invertGain is used to change the controls for driving backwards easily.
  // A negative value indicates you're driving backwards with forwards controls.
  double invertGain = 1.0;

  @SuppressWarnings({ "rawtypes", "unchecked" })
  public HID_Subsystem(final double velExpo, final double rotExpo, final double deadzone) {

    // setup persistent trims, use args for defaults.
    xExpoTrim = new Trim("HID_Driver", "ExpoX", velExpo);
    yExpoTrim = new Trim("HID_Driver", "ExpoY", velExpo);
    rotExpoTrim = new Trim("HID_Driver", "ExpoRot", rotExpo);
    dzTrim = new Trim("HID_Driver", "DeadZone", deadzone);

    // add trim callbacks, use local function so we can clamp and reset trim value
    xExpoTrim.addChangeCallback(this::updateExpo);
    yExpoTrim.addChangeCallback(this::updateExpo);
    rotExpoTrim.addChangeCallback(this::updateExpo);
    dzTrim.addChangeCallback(this::updateDeadzone);

    // allow slew rates to be tunable too
    xSlewTrim = new Trim("HID_Driver", "SlewX", 0.5);
    ySlewTrim = new Trim("HID_Driver", "SlewY", 0.5);
    rotSlewTrim = new Trim("HID_Driver", "SlewRot", 0.5);

    // moved slew rate here, was copied in multiple swerve drive mode commands
    xspeedLimiter = new SlewRateLimiter(xSlewTrim.getValue()); // [m/s2]
    yspeedLimiter = new SlewRateLimiter(ySlewTrim.getValue()); // [m/s2]
    rotLimiter = new SlewRateLimiter(rotSlewTrim.getValue()); // [rad/s2]

    // not sure I like creating new objs in callback /wo thread sync...
    xSlewTrim.addChangeCallback(() -> {
      xspeedLimiter = new SlewRateLimiter(xSlewTrim.getValue());
      return true;
    });
    ySlewTrim.addChangeCallback(() -> {
      yspeedLimiter = new SlewRateLimiter(ySlewTrim.getValue());
      return true;
    });
    rotSlewTrim.addChangeCallback(() -> {
      rotLimiter = new SlewRateLimiter(rotSlewTrim.getValue());
      return true;
    });

    // register the devices
    driver = new HIDInfo(Id.Driver.port);
    operator = new HIDInfo(Id.Operator.port);
    switchBoard = new HIDInfo(CommandSwitchboardController.class, Id.SwitchBoard.port);

    // configure driver shapers based on stick type (xbox or joystick)
    _driver = new AnalogSuppliers(driver);
    _operator = new AnalogSuppliers(operator);

    /**
     * All Joysticks are read and shaped without sign conventions.
     * Sign convention added on periodic based on the type of driver control
     * being used.
     */
    // configure driver expo shapers, use raw accessors, get expo value from
    // TrimTable
    velXShaper = new ExpoShaper(xExpoTrim.getValue(), _driver.getX);
    velYShaper = new ExpoShaper(yExpoTrim.getValue(), _driver.getY);
    swRotShaper = new ExpoShaper(rotExpoTrim.getValue(), _driver.getRot);

    // use persistent values and not what was passed in.
    updateExpo();
    updateDeadzone();

    // read some values to remove unused warning
    // CHANGED for 2022
    operator.genericHID.getRawAxis(0);
    switchBoard.genericHID.getRawAxis(0);

    // read initial buttons for each device - maybe used for configurions
    initDriverButtons = getButtonsRaw(Id.Driver);
    initAssistentButtons = getButtonsRaw(Id.Operator);
    initSwitchBoardButtons = getButtonsRaw(Id.SwitchBoard);
  }

  // Callbacks for setting new values over network Trim tables
  // returns ignored, just used for callback change on trim.
  boolean updateExpo() {
    // update all the expo, on any change no real need for 3 distinct functions.
    checkedUpdate(xExpoTrim, velXShaper);
    checkedUpdate(yExpoTrim, velYShaper);
    checkedUpdate(rotExpoTrim, swRotShaper);
    return true;
  }

  void checkedUpdate(Trim t, ExpoShaper es) {
    // expo coef must be 0 - 1.0 range
    double clampval = Math.clamp(t.getValue(), 0.0, 1.0);
    es.setExpo(clampval);
    if (clampval != t.getValue()) {
      // put the clamped value back into the network table entry
      t.setTrim(clampval);
    }
  }

  boolean updateDeadzone() {
    // deadzone for driver
    this.deadzone = dzTrim.getValue();
    velXShaper.setDeadzone(deadzone);
    velYShaper.setDeadzone(deadzone);
    swRotShaper.setDeadzone(deadzone);
    return true;
  }

  /**
   * SideBoard low level access or just fixed configuration for a controls set
   * This is a bit field that must be decoded into something meaningful. Buttons
   * start counting at 1, bits at zero button 1 = bit 0 1/0 button 2 = bit 1 2/0
   * ... button n = bit (n-1) 2^(n-1)/0
   * 
   * Use and/or logic to decode as needed.
   */
  public long getButtonsRaw(Id id) {
    return DriverStationBackend.getStickButtons(id.port);
  }

  // accesors for our specific command controllers to bind triggers
  public CommandGenericHID Driver() {
    return driver.getCommandGenericHID();
  }

  public CommandGenericHID Operator() {
    return operator.getCommandGenericHID();
  }

  public CommandGenericHID SwitchBoard() {
    return switchBoard.getCommandGenericHID();
  }

  // accesors for our specific command controllers to bind triggers
  public Object DriverCmdController() {
    return driver.getCommandController();
  }

  public Object OperatorCmdController() {
    return operator.getCommandController();
  }

  public Object SwitchBoardCmdController() {
    return switchBoard.getCommandController();
  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler frame and read all stick inputs
    // for all possible modes. This is a few extra calcs and could be made modal to
    // only read/shape the stick mode.

    // XYRot - field axis, pos X away from driver station, pos y to left side of
    // field
    // Added scale-factors for low-speed creeper mode
    velX = -xspeedLimiter.calculate(velXShaper.get() * scale_xy); // invert, so right stick moves robot, right, lowering
                                                                  // Y
    velY = -yspeedLimiter.calculate(velYShaper.get() * scale_xy); // invert, so forward stick is positive, increase X
    xyRot = -rotLimiter.calculate(swRotShaper.get() * scale_rot); // invert, so positive is CCW
  }

  @SuppressWarnings("WPILib.NoDiscard")
  public void startWatcher() {
    this.new HIDMonitorCmd();
  }

  public double getVelocityX() {
    return velX;
  }

  public double getVelocityY() {
    return velY;
  }

  public double getXYRotation() {
    return xyRot;
  }

  public double getVelocity() {
    return vel;
  }

  public double getRotation() {
    return z_rot;
  }

  public boolean isNormalized() {
    return true;
  }

  /*
   * Scales the stick, must be between 0.1 and 1.0
   */
  public void setStickScale(double scale_xy, double scale_rot) {
    this.scale_xy = Math.clamp(scale_xy, 0.1, 1.0);
    this.scale_rot = Math.clamp(scale_rot, 0.1, 1.0);
  }

  /**
   * Returns the stick scaling to 1.0
   */
  public void resetStickScale() {
    this.scale_rot = 1.0;
    this.scale_xy = 1.0;
  }

  /**
   * 
   * rightStickMotion<Driver || Operator>
   * 
   * Useful to abort commands with an unitl() option.
   * 
   * cmd.until(dc::rightStickMotionDriver)
   * 
   * @return true - stick moved past deadzone
   *         false - no stick
   */
  public boolean rightStickMotionDriver() {
    double x = Math.abs(_driver.getX.getAsDouble());
    double y = Math.abs(_driver.getY.getAsDouble());
    return (x > (deadzone * 2.0)) || (y > (deadzone * 2.0)); // 2x multiplier so doesn't abort too easily
  }

  public boolean rightStickMotionOperator() {
    double x = Math.abs(_operator.getX.getAsDouble());
    double y = Math.abs(_operator.getY.getAsDouble());
    return (x > (deadzone * 2.0)) || (y > (deadzone * 2.0)); // 2x multiplier so doesn't abort too easily
  }

  public long getInitialButtons(final Id id) {
    switch (id) {
      case Driver:
        return initSwitchBoardButtons;
      case Operator:
        return initAssistentButtons;
      case SwitchBoard:
        return initSwitchBoardButtons;
      default:
        return 0;
    }
  }

  public boolean readSideboard(SBButton buttonId) {
    // first getHID returns CommandGenericHID, 2nd returns the GenericHID which has
    // the button
    return this.switchBoard.getHID().getHID().getRawButton(buttonId.value);
    // The below isn't working. The above works. We don't have time to debug the
    // below. --nren 02-15-2023 9:50pm
    // int switches = getInitialButtons(Id.SwitchBoard);
    // int mask = 1 << (buttonId.value -1);
    // return (switches & mask) !=0 ? true : false ;
  }

  public void turnOnRumble(Id id, RumbleType type) {
    switch (id) {
      case Driver:
        driver.getHID().setRumble(type, 1);
      case Operator:
        operator.getHID().setRumble(type, 1);
      default:
        break;
    }
  }

  public void turnOffRumble(Id id, RumbleType type) {
    switch (id) {
      case Driver:
        driver.getHID().setRumble(type, 0);
      case Operator:
        operator.getHID().setRumble(type, 0);
      default:
        break;
    }
  }

  public boolean isConnected(Id id) {
    switch (id) {
      case Driver:
        return driver.getHID().isConnected();
      case Operator:
        return operator.getHID().isConnected();
      case SwitchBoard:
        return switchBoard.getHID().isConnected();
      default:
        return false;
    }
  }

  public class HIDMonitorCmd extends WatcherCmd {
    public HIDMonitorCmd() {
      addEntry("VX_cmd", () -> {
        return velX;
      }, 2);
      addEntry("VY_cmd", () -> {
        return velY;
      }, 2);
      addEntry("VRot_cmd", () -> {
        return xyRot;
      }, 2);
      addEntry("scale_xy", () -> {
        return scale_xy;
      }, 2);
      addEntry("scale_rot", () -> {
        return scale_rot;
      }, 2);
    }

  }

}
