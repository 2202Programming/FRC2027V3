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

public class TestConstantVelocity extends Command {
    final DriveTrainInterface drivetrain;
    final OdometryInterface odometry;
    final SwerveDriveKinematics kinematics;
    final SwerveModulePosition[] meas_pos; 
    final double[] initial_positions;

    final int Move_Delay = 25;
    final Timer timer;
    final Rotation2d heading0;

    SwerveModuleVelocity[] out_states;
    double time;
    double velocity;
    int delay_count;

    final ChassisVelocities park = new ChassisVelocities(0.0, 0.0, 0.0);
    ChassisVelocities moving;

    public TestConstantVelocity(double velocity, double time, double heading) {
        drivetrain = RobotContainer.getMechanism("drivetrain");
        odometry = RobotContainer.getMechanism("odometry");
        kinematics = drivetrain.getKinematics();
        meas_pos = drivetrain.getSwerveModulePositions();
        initial_positions = new double[meas_pos.length];
        addRequirements(drivetrain);
        timer = new Timer();
        this.time = time;
        this.velocity = velocity;
        heading0 = new Rotation2d(heading);

        if (velocity*time > 10.0) {
            System.out.println("WARNING: Test will move over 10m are you sure? Ensure the robot has room.");
        }
    }
    public TestConstantVelocity(double velocity, double time) {
        this(velocity, time, 0.0);
    }

    @Override
    public void initialize() {
        delay_count = 0;
        odometry.setPose(new Pose2d(0.0, 0.0, heading0));
        var x_vel = velocity * heading0.getCos();
        var y_vel = velocity * heading0.getSin();
        moving = new ChassisVelocities(x_vel, y_vel, 0.0);
        // no motion to start, but move angles, reset distance meters for measuring at end
        out_states = kinematics.toSwerveModuleVelocities(park);
        for (int i = 0; i < out_states.length; i++) out_states[i].angle = heading0;
        for (int i = 0; i < meas_pos.length; i++) {
             initial_positions[i] = meas_pos[i].distance;
        }
        timer.reset();
        timer.start();
    }

    @Override
    public void execute() {
        // wait Move_Delay frames to allow wheels to align, then go
        if (delay_count >= Move_Delay) {
            out_states = kinematics.toSwerveModuleVelocities(moving);
            timer.start();
        } else {
            delay_count++;
        }
        drivetrain.drive(out_states);
    }

    // Called once the command ends or is interrupted.
    @Override
    public void end(boolean interrupted) {
        out_states = kinematics.toSwerveModuleVelocities(park);
        drivetrain.drive(out_states);
        timer.stop(); 
        report_results();
    }

    // Returns true when the command should end.
    @Override
    public boolean isFinished() {
        return timer.hasElapsed(time);
    }

    public void report_results(){
        double expected_distance = velocity * timer.get();
        System.out.println("ConstantVelocityTest ran for " + timer.get() + " seconds.");
        System.out.println("Expected distance: "+ expected_distance + "[m]");
        for(int i=0; i < initial_positions.length; i++) {
            double moved = meas_pos[i].distance - initial_positions[i];
            System.out.println("\tmodule["+ i +"] moved="+ moved +"[m] " +
            "err= " + (moved - expected_distance)+"[m]" );
        }
    }
}
