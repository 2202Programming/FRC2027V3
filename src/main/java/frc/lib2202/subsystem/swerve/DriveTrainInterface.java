package frc.lib2202.subsystem.swerve;

import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.command2.SubsystemBase;

public abstract class DriveTrainInterface extends SubsystemBase {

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
