package frc.lib2202.command3.swerve.calibrate;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.system.Timer;
import org.wpilib.command3.Command;
import frc.lib2202.builder.RobotContainer;
import frc.lib2202.mechanism.OdometryInterface;
import frc.lib2202.mechanism.swerve.DriveTrainInterface;

public class TestRotateVelocity extends Command {

    final DriveTrainInterface drivetrain;
    final OdometryInterface odometry;
    final SwerveDriveKinematics kinematics;
    final SwerveModulePosition[] meas_pos;
    final double[] initial_positions;
    final Timer timer;

    SwerveModuleVelocity[] out_states;
    double time;
    double omega; // [deg/s]

    ChassisVelocities moving;
    Rotation2d heading0;

    public TestRotateVelocity(double omega, double time) {
        drivetrain = RobotContainer.getMechanism("drivetrain");
        odometry = RobotContainer.getMechanism("odometry");
        kinematics = drivetrain.getKinematics();
        meas_pos = drivetrain.getSwerveModulePositions();
        initial_positions = new double[meas_pos.length];
        timer = new Timer();
        addRequirements(drivetrain);
        heading0 = new Rotation2d(0);
        this.omega = omega / 57.3; // [rad/s]
        this.time = time;
    }

    @Override
    public void initialize() {
        drivetrain.setPositions(0.0);
        odometry.setPose(new Pose2d(0.0, 0.0, heading0));
        var x_vel = 0.0;
        var y_vel = 0.0;
        moving = new ChassisVelocities(x_vel, y_vel, omega);

        for (int i = 0; i < meas_pos.length; i++) {
            initial_positions[i] = meas_pos[i].distance;
        }
        timer.reset();
        out_states = kinematics.toSwerveModuleVelocities(moving);
        timer.start();
    }

    @Override
    public void execute() {
        drivetrain.drive(out_states);
    }

    // Called once the command ends or is interrupted.
    @Override
    public void end(boolean interrupted) {
        drivetrain.stop();
        timer.stop();
        report_results();
    }

    // Returns true when the command should end.
    @Override
    public boolean isFinished() {
        return timer.hasElapsed(time);
    }

    public void report_results() {
        //TODO fix math here for linear distance for given rotation and chasssis geometry.
        // this math is wrong.  - dpl 2/7/2026
        double expected_distance = omega * timer.get();
        System.out.println("ConstantVelocityTest ran for " + timer.get() + " seconds.");
        System.out.println("Expected distance: " + expected_distance + "[m]");
        for (int i = 0; i < initial_positions.length; i++) {
            double moved = meas_pos[i].distance - initial_positions[i];
            System.out.println("\tmodule[" + i + "] moved=" + moved + "[m] " +
                    "err= " + (moved - expected_distance) + "[m]");
        }
    }
}
