package frc.lib2202.mechanism;

import static frc.lib2202.Constants.DEGperRAD;
import static frc.lib2202.Constants.DT;

import java.util.function.Function;

import org.wpilib.command3.Mechanism;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.hardware.hal.can.CANJNI;
import org.wpilib.hardware.hal.can.CANStatus;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableEntry;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.system.Timer;
import static org.wpilib.units.Units.Milliseconds;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.hardware.Pigeon2;
import com.ctre.phoenix6.sim.Pigeon2SimState;

import frc.lib2202.builder.RobotContainer;
import frc.lib2202.command3.WatcherCmd;
import frc.lib2202.command3.pathing.AllianceAwareGyroReset;
import frc.lib2202.mechanism.swerve.DriveTrainInterface;
import frc.lib2202.mechanism.swerve.IHeadingProvider;
import frc.lib2202.util.ModMath;

public class Sensors implements Mechanism, IHeadingProvider {
  /**
   * Creates a new Sensors.
   * 
   * This class will collect various robot sensors and ensure they are sampled and
   * filtered together.
   * 
   * Code copied from 2025 sensors_subsystem.
   * Only supports Pigeon, we no longer use NavX.
   * 
   */

  // if no-args Sensors is used, this is our typical ID.
  // Otherwise use custom constructor with an ID from your robots Constants file.
  final static int PIGEON_IMU_CAN = 60;

  final int NT_UPDATE_FRAME = 10; 
  int log_counter = 0;

  private NetworkTable table;
  //CAN
  private NetworkTableEntry nt_canUtilization;
  private NetworkTableEntry nt_canTxError;
  private NetworkTableEntry nt_canRxError;
  // angles
  private NetworkTableEntry nt_yaw;
  private NetworkTableEntry nt_yaw_offset;
  private NetworkTableEntry nt_yaw_Z;
  private NetworkTableEntry nt_yaw_dot;
  private NetworkTableEntry nt_roll;
  private NetworkTableEntry nt_roll_dot;
  private NetworkTableEntry nt_pitch;
  private NetworkTableEntry nt_pitch_dot;
  
  // Sensors & CAN monitoring
  final Pigeon2 m_pigeon;
  final CANStatus m_canStatus;
  final CANPort m_canPort;
  final CANBus  m_phCanBus;   // phoenix canbus pigeon is on

  // Simulation TBD
  boolean simInit = false;
  Pigeon2SimState simPigeon;
  
  // measured angles and rates, in degrees
  double m_roll;
  double m_roll_d;
  double m_pitch;
  double m_pitch_d;
  double m_yaw;         //[deg] includes offset forced to +-180
  double m_yaw_offset;  //[deg] avoid CAN io, so track offset on resetting gyro
  double m_yaw_Z;       //[deg] uses pigeon.getYaw, debugging [deg]
  double m_yaw_d;       //[deg/s]
  
  //accelerations
  double m_Xaccel;
  double m_Yaccel;
  double m_Zaccel;

  //bias offsets measured at power up
  final int BIAS_SAMPLES = 5; // [count]
  final double BIAS_DELAY = 0.2; // [s]
  double m_roll_bias; // [deg]
  double m_pitch_bias; // [deg]
  double m_yaw_bias; // [deg] measured, but not corrected for

  // set this to true to default to pigeon
  public Pose2d autoStartPose;
  public Pose2d autoEndPose;


  // no-args
  public Sensors(){
    this(PIGEON_IMU_CAN, CANPort.CAN_S0);
    System.out.print("Sensors() no-args constructor used, Pigeon on CANID=" + PIGEON_IMU_CAN);
  }

  public Sensors(int pigeon_can_id, CANPort canPort) {

    // Default state is querying the sensors at 50Hz
    // https://docs.wpilib.org/en/latest/docs/software/commandbased/commands-v3/migration-guide.html#subsystems-become-mechanisms
    setDefaultCommand(run(coroutine -> {
      while (true) {
        if(RobotBase.isReal())
          periodic();
        else
          simulationPeriodic();
        coroutine.wait(Milliseconds.of(20)); // 50Hz poll time. 
      }
    }).named("Sensors Periodic"));

    // alocate sensors
    m_canStatus = new CANStatus();
    m_canPort = canPort;
    m_phCanBus = new CANBus(canPort);
    m_pigeon = new Pigeon2(pigeon_can_id, m_phCanBus );
    m_pigeon.reset();
    m_yaw_offset = 0.0;
    m_pigeon.clearStickyFaults();

    // setup network table
    table = NetworkTableInstance.getDefault().getTable("Sensors");
    nt_canUtilization = table.getEntry("CanUtilization");
    nt_canRxError = table.getEntry("CanRxError");
    nt_canTxError = table.getEntry("CanTxError");

    //nt_rotation = table.getEntry("Rotation");
    nt_pitch = table.getEntry("Pitch");
    nt_roll = table.getEntry("Roll");
    nt_yaw = table.getEntry("Yaw");
    nt_yaw_offset = table.getEntry("yawOffset");
    nt_yaw_Z = table.getEntry("yaw_Z");

    nt_yaw_dot = table.getEntry("YawDot");
    nt_pitch_dot = table.getEntry("PitchDot");
    nt_roll_dot = table.getEntry("RollDot");

    calibrate();
    log();
  }

  // @Override
  public void calibrate() {
    double roll_bias = 0.0, pitch_bias = 0.0, yaw_bias = 0.0;
    for (int i = 0; i < BIAS_SAMPLES; i++) {

      // dpl - not sure how much these differ
      // roll_bias += m_pigeon.getRotation3d().getX() * 180.0 / Math.PI;// Roll
      // pitch_bias += m_pigeon.getRotation3d().getY() * 180.0 / Math.PI;// Pitch
      // yaw_bias += m_pigeon.getRotation3d().getZ() * 180.0 / Math.PI;// Yaw

      // use pigeon's direct r/p/y
      roll_bias += m_pigeon.getRoll().getValueAsDouble();
      pitch_bias += m_pigeon.getPitch().getValueAsDouble();
      yaw_bias += m_pigeon.getYaw().getValueAsDouble();
      Timer.delay(BIAS_DELAY);
    }
    // save bias value to subtract from live measurements
    m_roll_bias = roll_bias / (double) BIAS_SAMPLES;
    m_pitch_bias = pitch_bias / (double) BIAS_SAMPLES;
    m_yaw_bias = yaw_bias / (double) BIAS_SAMPLES;

    System.out.println("\t\tSensors measured yaw_bias= " + m_yaw_bias );
    System.out.println("\t\tSensors measured pitch_bias= " + m_pitch_bias );
    System.out.println("\t\tSensors measured roll_bias= " + m_roll_bias );
    
    // add callback when gyro changes
    AllianceAwareGyroReset.AddRotationCallback(this::setRotation2d);
  }

 /**
  * Vestige of CommandV2/Subsystem arch, converted into the default
  * command for this mechanism.
  * 
  * @see org.wpilib.command3.Mechanism#setDefaultCommand(org.wpilib.command3.Command)
  * @see {@link #simulationPeriodic() simulationPeriodic} for simulation support
  */
  private void periodic() {
    // CCW positive
    m_yaw_Z = ModMath.fmod360_2(m_pigeon.getRotation3d().getZ() * 180.0 / Math.PI
            + m_yaw_offset); // quaternian-based works in field centric
    // m_pitch = (m_pigeon.getRotation3d().getY() * 180.0 / Math.PI) - m_pitch_bias;
    // m_roll = (m_pigeon.getRotation3d().getX() * 180.0 / Math.PI) - m_roll_bias;

    // pigeon gets done with (false) so as not to wait, using cached value

    // Use the direct r/p/y from pigeon instead of above unpack from 3d ... not sure of difference 
    m_roll = m_pigeon.getRoll(false).getValueAsDouble() - m_roll_bias;
    m_pitch = m_pigeon.getPitch(false).getValueAsDouble() - m_pitch_bias;

    // this wasn't working in FieldCentric, had -m_pigeon.getYaw(), could be sign...?
    m_yaw = ModMath.fmod360_2(m_pigeon.getYaw(true).getValueAsDouble() 
      + m_yaw_offset); 
    
    // Getting the angular velocities [deg/s]
    m_roll_d = m_pigeon.getAngularVelocityXWorld(false).getValueAsDouble();
    m_pitch_d = m_pigeon.getAngularVelocityYWorld(false).getValueAsDouble();
    m_yaw_d = m_pigeon.getAngularVelocityZWorld(true).getValueAsDouble();
   
    // read accelerations - these are in g, correct for angle then convert / to m/s2
    m_Xaccel = m_pigeon.getAccelerationX(false).getValueAsDouble();
    m_Yaccel = m_pigeon.getAccelerationY(false).getValueAsDouble();
    m_Zaccel = m_pigeon.getAccelerationZ(false).getValueAsDouble();
    log();
  }

  // use sdt to fake gryo
  DriveTrainInterface sdt = null;

  void setupSimulation() {
    sdt = RobotContainer.getMechanismOrNull("drivetrain");
    simPigeon = m_pigeon.getSimState();
    simPigeon.setSupplyVoltage(12.0);
    simInit = true;
  }

  public void simulationPeriodic() {
    if (!simInit) setupSimulation();    
    if (sdt == null) return;
    var field_speeds = sdt.getFieldRelativeSpeeds();
    var yaw_rate = field_speeds.omega * DT * DEGperRAD;
    simPigeon.addYaw(yaw_rate);
    simPigeon.setAngularVelocityZ(yaw_rate);
    
  }

  public void log() {
    //grab rounding funcs from watcher, todo make this use watchercmd apply() not needed then
    final Function<Double,Double> fmt2 = WatcherCmd::fmt2;
    final Function<Double,Double> fmt2Deg = WatcherCmd::fmt2toDeg;
    if ((log_counter++ % NT_UPDATE_FRAME) == 0) {

      CANJNI.getCANStatus(m_canPort.value, m_canStatus);
      nt_canUtilization.setDouble(m_canStatus.percentBusUtilization);
      nt_canRxError.setNumber(m_canStatus.receiveErrorCount);
      nt_canTxError.setNumber(m_canStatus.transmitErrorCount);

      nt_yaw.setDouble(fmt2.apply(getYaw()));
      nt_yaw_offset.setDouble(fmt2.apply(m_yaw_offset));
      nt_yaw_Z.setDouble(fmt2.apply(m_yaw_Z));    //should be deg already
  
      //yaw, roll, pitch
      //nt_rotation.setDouble(fmt2.apply(getRotation2d().getDegrees()));
      nt_roll.setDouble(fmt2Deg.apply(getRoll()));
      nt_pitch.setDouble(fmt2Deg.apply(getPitch()));
      // and their rates
      nt_yaw_dot.setDouble(fmt2.apply(getYawRate()));
      nt_roll_dot.setDouble(fmt2.apply(getRollRate()));
      nt_pitch_dot.setDouble(fmt2.apply(getPitchRate()));
    }
  }

  // All accessors return values measured in the periodic()
  public double getRoll() {
    return m_roll;
  }

  public double getPitch() {
    return m_pitch;
  }

  public double getPitchRate() {
    return m_pitch_d;
  }

  public double getRollRate() {
    return m_roll_d;
  }

   /**
   * Return the rate of rotation of the yaw gyro.
   *
   * <p>
   * The rate is based on the most recent reading of the gyro analog value
   *
   * <p>
   * The rate is expected to be positive as the gyro turns clockwise when looked
   * at from the top. It needs to follow the NED axis convention.
   *
   * @return the current yaw rate in degrees per second
   */
  // @Override
  public double getYawRate() {
    return m_yaw_d;
  }

  public double getXAccel() {
    return m_Xaccel;
  }

  public double getYAccel() {
    return m_Yaccel;
  }

  public double getZAccel() {
    return m_Zaccel;
  }

  /*
   * not sure why these would be needed - Mr.L 2//22/2023
   * public double getTotalTilt() {
   * return Math.sqrt(Math.pow(getPitch(), 2) + Math.pow(getRoll(), 2));
   * }
   * 
   * public double getTotalTiltRate() {
   * return Math.sqrt(Math.pow(getPitchRate(), 2) + Math.pow(getRollRate(), 2));
   * }
   */

  /**
   * Return the heading of the robot in degrees.
   *
   * <p>
   * The heading angle, yaw, is on range -180 to +180. The pigeon's continuous,
   * angle is converted via ModMath.fmod360_2() thus +180 deg range. Algorithms must
   * deal with the discontinuity.  WPILib PID can be setup to deal with discontinuties.
   * <p>
   * In global coordinate terms this means:
   *    0 -> heading away from Blue.
   *  180 -> heading away from Red.
   * <p>
   * The angle is expected to increase as the gyro turns clockwise when looked at
   * from the top. It needs to follow the NED axis convention.
   * <p>
   * This heading is based on integration of the returned rate from the gyro.
   *
   * @return current heading of the robot in degrees. (+/- 180)
   */
  public double getYaw() {
    return m_yaw;
  }

  /*
   * setYaw() - will do a CAN IO call
   * use setRotation2d() which tracks offset and doesn't use CAN blocking call.
   */
  @Deprecated
  public void setYaw(double yawDegrees) {
    m_pigeon.setYaw(yawDegrees);
    m_yaw_offset = 0.0;  //no offset needed, gyro state set
    DriverStationErrors.reportError("***DEPRECATED setYaw() <== " + yawDegrees, false);
  }
  @Deprecated
  public void setYaw(Rotation2d rotation) {
    setYaw(rotation.getDegrees());
  }

  /**
   * Return the heading of the robot as a
   * {@link org.wpilib.math.geometry.Rotation2d}.
   *
   * <p>
   * Rotation2d created from getYaw() so uses same conventions and (+-)180 range.
   * <p>
   * The angle is expected to increase as the gyro turns counterclockwise when
   * looked at from the top. It needs to follow the NWU axis convention.
   *
   * @return the current heading of the robot as a 
   *   {@link org.wpilib.math.geometry.Rotation2d}.
   */
  // @Override
  public Rotation2d getRotation2d() {
    return Rotation2d.fromDegrees(m_yaw); // note sign
  }

  /*
   * set the gyro to the new value by adjusting the offset, the actual
   * gyro is not changed. This avoids expensive CAN set call. (100ms worst case)
   * This is the preferred call.
   */
  public void setRotation2d(Rotation2d newrot) {
    double rawYaw = ModMath.fmod360_2(m_yaw - m_yaw_offset); // take out current offset for raw gyro's yaw
    m_yaw = ModMath.fmod360_2(newrot.getDegrees());
    m_yaw_offset = m_yaw - rawYaw;  
  }

  // 2/12/2025 We shouldn't have to mess with pose and setYaw. Odometry seems to handle
  // tracking yaw offsets now.
  // deprcate and see where we still might use these.
  @Deprecated
  public void setAutoStartPose(Pose2d pose) {
    autoStartPose = new Pose2d(pose.getTranslation(), pose.getRotation());
    setYaw(pose.getRotation()); // set gyro to starting heading so it's in field coordinates.
    DriverStationErrors.reportError("***DEPRECATED Auto Start Pose set: " + pose, false);
  }

  @Deprecated
  public void setAutoEndPose(Pose2d pose) {
    autoEndPose = new Pose2d(pose.getTranslation(), pose.getRotation());

    // expected difference in heading from start of auto to end
    Rotation2d autoRot = autoStartPose.getRotation().minus(autoEndPose.getRotation());

    // gyro should power on at zero heading which would be our auto start position's
    // heading. So any angle off zero is the difference from start to end per the
    // gyro
    // not sure if this should be added or subtracted
    Rotation2d rotError = autoRot.minus(Rotation2d.fromDegrees(getYaw()));

    System.out.println("***Auto End Pose set: " + pose);
    System.out.println("***Rotation difference per Pose: " + autoRot.getDegrees());
    System.out.println("***Rotation difference per Gyro: " + getYaw());
    System.out.println("***Difference: " + rotError.getDegrees());

    /*
     * Idea below for correcting pose angle
     * Since before we run each path we set our pose to the starting position,
     * it's possible that our "true" heading (as determined by gryo) is not exactly
     * the starting heading of the new path.
     * The end of the prior path should be the start of the new path, but presumably
     * the rotation is not perfectly aligned (PID errors)
     * So with multiple paths this rotation error in pose may accumulate?
     */
    // RobotContainer.RC().drivetrain.resetAnglePose(pose.getRotation().minus(rotError));
    DriverStationErrors.reportError("***DEPRECATED Auto End Pose set: " + pose, false);
  }
}
