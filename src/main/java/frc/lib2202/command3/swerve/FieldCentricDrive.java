package frc.lib2202.command3.swerve;

import org.wpilib.command3.Command;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.tunable.Tunables;

import frc.lib2202.builder.RobotContainer;
import frc.lib2202.builder.RobotLimits;
import frc.lib2202.mechanism.hid.HID_Subsystem;
import frc.lib2202.mechanism.swerve.DriveTrainInterface;
import frc.lib2202.mechanism.swerve.IHeadingProvider;

/*
  Driver controls the robot using field coordinates.
    X,Y, Rotation
*/
public class FieldCentricDrive extends Command {

  final DriveTrainInterface drivetrain;
  final IHeadingProvider gyro;
  final SwerveDriveKinematics kinematics;
  final HID_Subsystem dc;
  final RobotLimits limits;

  // output to Swerve Drivetrain
  double xSpeed, ySpeed, rot;
  Rotation2d currrentHeading;
  SwerveModuleVelocity[] output_states;
  
  
  public FieldCentricDrive() {
    this.dc = RobotContainer.getMechanism("DC");       //driverControls
    this.drivetrain = RobotContainer.getMechanism("drivetrain");
    this.gyro = RobotContainer.getRobotSpecs().getHeadingProvider(); 
    this.limits = RobotContainer.getRobotSpecs().getRobotLimits();

    addRequirements(drivetrain);
    this.kinematics = drivetrain.getKinematics();
  }

  @Override
  public void initialize() {
     Tunables.addBoolean("DriveFieldCentric", true);
  }

  void calculate() {
    // Get the x speed. We are inverting this because Xbox controllers return
    // negative values when we push forward.
    xSpeed = dc.getVelocityX() * limits.kMaxSpeed;
    ySpeed = dc.getVelocityY() * limits.kMaxSpeed;
    rot = dc.getXYRotation() * limits.kMaxAngularSpeed;

    // Clamp speeds/rot from the Joysticks
    xSpeed = Math.clamp(xSpeed, -limits.kMaxSpeed, limits.kMaxSpeed);
    ySpeed = Math.clamp(ySpeed, -limits.kMaxSpeed, limits.kMaxSpeed);
    rot = Math.clamp(rot, -limits.kMaxAngularSpeed, limits.kMaxAngularSpeed);

    currrentHeading = gyro.getHeading();
    //convert field centric speeds to robot centric
    ChassisVelocities tempChassisSpeed = (MatchState.getAlliance().get().equals(Alliance.BLUE)) 
        ? new ChassisVelocities( xSpeed,  ySpeed, rot).toRobotRelative(currrentHeading) 
        : new ChassisVelocities(-xSpeed, -ySpeed, rot).toRobotRelative(currrentHeading); 
        // if on red alliance you're looking at robot from opposite. Pose is in blue coordinates so flip if red

    output_states = kinematics.toSwerveModuleVelocities(tempChassisSpeed);
  }

  @Override
  public void execute() {
    calculate();
    drivetrain.drive(output_states);
  }

  @Override
  public void end(boolean interrupted) {
    drivetrain.stop();
    Tunables.addBoolean("DriveFieldCentric", false);
  }

}