package frc.lib2202.command3.swerve;

import org.wpilib.tunable.Tunables;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModuleVelocity;

import org.wpilib.command3.Command;
import frc.lib2202.builder.RobotContainer;
import frc.lib2202.builder.RobotLimits;
import frc.lib2202.mechanism.hid.HID_Subsystem;
import frc.lib2202.mechanism.swerve.DriveTrainInterface;

/* Current driving behavior:
  Starts in field centric
  B will toggle between field centric and intake centric
  Holding right trigger will switch to hub centric until you let go, then it will go back to original mode
          (either field or intake centric, depending what you started in)
  If in intake centric and you try to rotate with left joystick, will drop back to field centric mode.
*/
public class RobotCentricDrive extends Command {

  final DriveTrainInterface drivetrain;
  final HID_Subsystem dc;
  final SwerveDriveKinematics kinematics;
  final RobotLimits limits;

  // output to Swerve Drivetrain
  double xSpeed, ySpeed, rot;
  SwerveModuleVelocity[] output_states;

  double log_counter = 0;

public RobotCentricDrive() {
    this(RobotContainer.getMechanism("drivetrain"),
         RobotContainer.getMechanism("DC"));
    }

  public RobotCentricDrive(DriveTrainInterface drivetrain, HID_Subsystem dc) {
    this.dc = dc;
    this.drivetrain = drivetrain;
    this.limits = RobotContainer.getRobotSpecs().getRobotLimits();

    addRequirements(drivetrain);
    this.kinematics = drivetrain.getKinematics();
  }


  @Override
  public void initialize() {
    Tunables.addBoolean("DriveRobotCentric", true);
  }

  void calculate() {
    xSpeed = dc.getVelocityX() * limits.kMaxSpeed;
    ySpeed = dc.getVelocityY() * limits.kMaxSpeed;
    rot = dc.getXYRotation() * limits.kMaxAngularSpeed;

    // Clamp speeds/rot from the Joysticks
    xSpeed = Math.clamp(xSpeed, -limits.kMaxSpeed, limits.kMaxSpeed);
    ySpeed = Math.clamp(ySpeed, -limits.kMaxSpeed, limits.kMaxSpeed);
    rot = Math.clamp(rot, -limits.kMaxAngularSpeed, limits.kMaxAngularSpeed);

    output_states = kinematics.toSwerveModuleVelocities(new ChassisVelocities(xSpeed, ySpeed, rot));
  }

  @Override
  public void execute() {
    calculate();
    drivetrain.drive(output_states);
  }

  @Override
  public void end(boolean interrupted) {
    Tunables.addBoolean("DriveRobotCentric", false);
    drivetrain.stop();
  }

}
