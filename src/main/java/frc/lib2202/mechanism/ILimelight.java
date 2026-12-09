package frc.lib2202.mechanism;

import java.util.List;

import org.wpilib.fields.Field;
import org.wpilib.fields.FieldTag;
import org.wpilib.math.geometry.Rotation2d;
import com.limelightvision.Limelight;
import com.limelightvision.PoseEstimate;
//import frc.lib2202.subsystem.LimelightHelpers.RawFiducial;
import com.limelightvision.IMUData;
import com.limelightvision.IMUMode;
import com.limelightvision.LEDMode;
import com.limelightvision.FiducialTarget;

// fairly complete set of commads to support various LL modes,
// a composite of what we've used over past few years.
// Some simple api are implemented here, complex or stateful usage is
// handled in the subsystem implementing interface.
//
public interface ILimelight {

    public class Retro {
        public boolean valid;
        public double txDegrees;
        public double tyDegrees;
        public double targetAreaPercent;
        public double txDegreesNoCrosshair;
        public double tyDegreesNoCrosshair;

        public Retro(Limelight  ll){
            var results = ll.getLatestResults();
            valid = results.valid;     //.getTV();
            txDegrees = results.txDegrees; //LimelightHelpers.getTX(ll_name);
            tyDegrees = results.tyDegrees; //LimelightHelpers.getTY(ll_name);
            targetAreaPercent = results.targetAreaPercent; //LimelightHelpers.getTA(ll_name);
            txDegreesNoCrosshair = results.txDegreesNoCrosshair;    //LimelightHelpers.getTXNC(ll_name);
            tyDegreesNoCrosshair = results.tyDegreesNoCrosshair;    //LimelightHelpers.getTYNC(ll_name);    
        }
    }

    // field and tags
    public Field getField();
    public void setField(Field field);
    public int[] getTargetTags();
    public int[] setTargetTags(List<FieldTag> tags);
    public int[] setTargetTags(int[] tag_ids);
    public int[] resetTargetTags();

    // LL modes - retro or MT1/2
    public void setUseRetro(boolean use_retro);     // switches to retro mode
    public boolean getUseRetro();
    public boolean getUse_MT1();
    public void setUse_MT1(boolean use_mt1);  //switches to apriltag mode
    public boolean getUse_MT2();
    public void setUse_MT2(boolean use_mt1);

    // target bools
    public boolean getRejectUpdate();
    public boolean getTargetValid();

    // Access the MT data
    public PoseEstimate getMt1(); //doesn't require orientation updates
    public PoseEstimate getMt2(); // must use orientation updates, or at least 1 seed with internal IMU
    public void setRobotOrientation(Rotation2d heading);  // must call atleast once, depending on imu_mode
    
    // access reflector & pipeline
    public void setPipelineIndex(int pipe);
    public int getPipelineIndex();  
    public int setRetroPipeline(int new_retro_pipe);
    public int setMTPipeline(int new_mt_pipe);
    public void resetDefaultPipelines();
    
    // LED
    public void enableLED();
    public void disableLED();
    public LEDMode getLEDMode();
    public LEDMode setLEDMode(LEDMode mode);
    public boolean getLEDOn();
    
    public Retro getRetro();
    public boolean getRetroValid();

    // IMU for LL4
    public void setIMUMode(IMUMode mode);
    public IMUMode getIMUMode();
    public void setUseIMU(boolean use_imu);
    public boolean getUseIMU();
    public IMUData getIMUData();

    //if supported, allow switching frame processing rates.
    public void lowPowerMode();
    public void normalPowerMode();
    
    //Returns the RawFiducial for the tagID or null if we don't see it.
    public FiducialTarget checkForTarget(int tagID);
    public FiducialTarget[] getFiducialTargets();
}        

