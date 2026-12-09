package frc.lib2202.command3.pathing;

import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

public class AllianceAwareGyroReset extends AlianceAwareSetPose {  
  static final Pose2d Heading0 =  new Pose2d(null,  Rotation2d.fromDegrees(0.0));
  static final Pose2d Heading180 = new Pose2d(null, Rotation2d.fromDegrees(180.0));

  // Shares static callbacks in AlianceAwareSetPose to update subscribers
  // Subsystems can call the static Add<Pose2d|Rotation2d>Callback() to ensure they are updated.

  //resets the robot rotation/gyro, assuming robot is facing AWAY from driver, and will use alliance
  //to determine if that means 0 or 180 degrees.
  public AllianceAwareGyroReset() {}
  
  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
    Pose2d rot_only = (MatchState.getAlliance().get() == Alliance.BLUE) ? Heading0 : Heading180;    
    call_consumers(rot_only);
  }
}
