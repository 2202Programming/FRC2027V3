// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.lib2202.command.swerve;

import static frc.lib2202.Constants.DEGperRAD;

import org.wpilib.command2.Command;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.system.Timer;
import org.wpilib.tunable.Tunables;

import com.limelightvision.FiducialTarget;

import frc.lib2202.builder.RobotContainer;
import frc.lib2202.subsystem.ILimelight;
//import frc.lib2202.subsystem.LimelightHelpers;
//import frc.lib2202.subsystem.LimelightHelpers.RawFiducial;
import frc.lib2202.subsystem.OdometryInterface;
import frc.lib2202.subsystem.swerve.DriveTrainInterface;

public class FaceToTag extends Command {
  private final DriveTrainInterface drivetrain;
  private final OdometryInterface odometry;
  private final ILimelight limelight;
  String llname;
  double TimeOut = 3.0;  //giveup if we take too long

  double xSpeed, ySpeed, rot;
  SwerveModuleVelocity[] vision_out;
  ChassisVelocities zero_cs = new ChassisVelocities(0.0, 0.0, 0.0);

  PIDController centeringPid;
  double centering_kP = 3.5; //Can be increased more a little bit but too much makes it giggly when its far
  double centering_kI = 0;
  double centering_kD = 0;
  double centeringPidOutput = 2.0;

  Rotation2d currentAngle;
  double min_rot_rate = 6.0;

  final double vel_tol = 2.0;  // [deg/s]
  final double pos_tol = 2.0;  // [deg]
  final double max_rot_rate = 45.0; // [deg/s]

  // final double high_tape_Y = 21.0;
  // final double mid_tape_Y = 0.0;
  // final double high_tape_goal = -16.0;
  // final double mid_tape_goal = -24.6;
  // final double max_yaw_error = 15.0; // max number of degrees the target can be off and we still think it's legit
  // boolean lastValidity = false;
  // boolean currentValidity = false;

  private Timer timer;
  //private boolean valid_tag = false;
  private int targetID;

  final int redTargetID;
  final int blueTargetID;


  private final SwerveDriveKinematics kinematics;
  private SwerveModuleVelocity[] no_turn_states;
  private boolean hasTarget = true;

  /**
   * Code that angle itself so that it is facing toward tag
   * Make sure to check tag is in view by code before running
   * have same checkForTarget method in parents for this command.
   * This should have been able to solved by having it in initialize but it is going to give us bug due to cycle call of isFinished.
   * 
   * @param TagID AprilTag ID to face
   */

   /**
   * Face to tag will take a tag ID and then have us change our heading till we can see said tag.
   *
   * @param TagID Takes the tag we are looking for.
   */

   public FaceToTag(int targetID, double timeout) {
    this(targetID, targetID, timeout);  //use same target for either red or blue
  }

  public FaceToTag(int redTargetID, int blueTargetID, double timeout) {
    this.redTargetID = redTargetID;
    this.blueTargetID = blueTargetID;

    limelight = RobotContainer.getSubsystem("limelight");
    drivetrain = RobotContainer.getSubsystem("drivetrain");
    odometry = RobotContainer.getSubsystem("odometry");

    addRequirements(drivetrain);

    centeringPid = new PIDController(centering_kP, centering_kI, centering_kD);
    centeringPid.setTolerance(pos_tol, vel_tol);
    timer = new Timer();
    kinematics = drivetrain.getKinematics();
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
    targetID = (MatchState.getAlliance().get() == Alliance.BLUE) ? blueTargetID: redTargetID;
    no_turn_states = kinematics.toSwerveModuleVelocities(zero_cs);
    vision_out = kinematics.toSwerveModuleVelocities(zero_cs);
    timer.restart();
    System.out.println("FaceToTag: initialize, initial heading: " + odometry.getPose().getRotation().getDegrees());
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    SwerveModuleVelocity[] output;
    
    calculate();
    if(!hasTarget){//To avoid error if not seeing tag
      return;
    }
    output = (hasTarget) ? vision_out : no_turn_states;
    drivetrain.drive(output);
  }

  private void calculate() {
    // getting value from limelight
    FiducialTarget[] tags = limelight.getFiducialTargets();
    double tagXfromCenter = 0;
    hasTarget = false;

    for (FiducialTarget tag : tags) {
      if (tag.fiducialId == targetID) {
        tagXfromCenter = tag.txDegrees;
        hasTarget = true;
        break;
      }
    }
    
    Tunables.addDouble("Face2Tag/XFromCenter", tagXfromCenter);
    Tunables.addBoolean("Face2Tag/hasTarget", hasTarget);

    if (hasTarget) {// this should be true all the time unless the tag is lost

      centeringPidOutput = centeringPid.calculate(tagXfromCenter, 0.0);
      double min_rot = Math.signum(centeringPidOutput) * min_rot_rate;
      rot = Math.clamp(centeringPidOutput + min_rot, -max_rot_rate, max_rot_rate) / DEGperRAD; // convert to radians
      vision_out = kinematics.toSwerveModuleVelocities(
        new ChassisVelocities(0, 0, rot)
            .toRobotRelative(odometry.getPose().getRotation()));
    }
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    System.out.println("***FaceToTag: End...");
    drivetrain.drive(kinematics.toSwerveModuleVelocities(
      new ChassisVelocities(0, 0, 0)
          .toRobotRelative(odometry.getPose().getRotation())));
    timer.stop();
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return centeringPid.atSetpoint() || timer.hasElapsed(TimeOut);// end if it takes more than 3 sec checkForTarget to make sure
  }

}