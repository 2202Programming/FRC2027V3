package frc.lib2202.mechanism.swerve;

import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.command3.Mechanism;

public abstract class DriveTrainInterface implements Mechanism {

    public abstract void drive(SwerveModuleVelocity[] states);

    public abstract void stop();

    public abstract SwerveModulePosition[] getSwerveModulePositions();

    public abstract ChassisVelocities getChassisVelocities();

    //TODO - how to deal with swerve or non-swerve platforms... @Nathan
    public abstract SwerveDriveKinematics getKinematics();

    public abstract ChassisVelocities getFieldRelativeSpeeds();
    
    public abstract void setPositions(double position);

    public abstract void driveRobotRelative(ChassisVelocities chassisSpeed);
}
