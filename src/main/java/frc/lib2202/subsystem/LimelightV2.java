package frc.lib2202.subsystem;

import java.util.List;

import org.wpilib.command2.SubsystemBase;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.fields.Field;
import org.wpilib.fields.FieldTag;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;

import com.limelightvision.FiducialTarget;
import com.limelightvision.IMUData;
import com.limelightvision.IMUMode;
import com.limelightvision.LEDMode;
import com.limelightvision.Limelight;
import com.limelightvision.PoseEstimate;
import com.limelightvision.PoseEstimateType;

import frc.lib2202.builder.RobotContainer;
import frc.lib2202.command.pathing.AllianceAwareGyroReset;
import frc.lib2202.subsystem.swerve.IHeadingProvider;

public class LimelightV2 extends SubsystemBase implements ILimelight {
    final static int LOW_POWER_FRAME_SKIP = 100;

    //always bet on blue
    final PoseEstimateType MT1 = PoseEstimateType.MT1_WPIBLUE;
    final PoseEstimateType MT2 = PoseEstimateType.MT2_WPIBLUE;

    // Field Tags and info
    Field m_field = null;
    int[] m_all_tag_ids = null; // all tags on the field. set on loading field.
    int[] m_target_ids = null; // tag ids to filter on (other tag ignored)

    // IMU
    boolean m_use_imu = false;
    IMUData m_imu_data = null;

    // LL settings
    IMUMode m_imu_mode = IMUMode.EXTERNAL_SEED_INTERNAL;
    boolean m_use_mt1 = false; // there are times mt1 may be better, when gyro can't be used.
    boolean m_use_mt2 = true; //
    boolean m_use_retro = false; // enable reflective tape
    int m_pipe = 0;

    // LL outputs retro-reflective
    int m_retro_pipe_default = -1;
    int m_retro_pipe = -1;
    Retro retro;

    // LL outputs MT
    int m_FieldTag_pipe_default = -1;
    int m_FieldTag_pipe = -1;
    int m_tag_count = 0;

    // Field Tag PoseEstimates
    Boolean m_mt1_valid = false;
    Boolean m_mt2_valid = false;
    boolean m_reject_update = false;
    PoseEstimate m_mt1;
    PoseEstimate m_mt2;

    LEDMode m_LedMode;

    // Requried devices
    final IHeadingProvider m_gyro; // pigeon or other gyro needed for MT2, not MT1
    final String m_name; // name of this LL, needed if multiple LL are used.
    final Limelight m_ll;

    public LimelightV2() {
        this("limelight");
    }

    public LimelightV2(String name) {
        this(name, new Pose3d()); // 0,0,0... not great
    }

    public LimelightV2(String name, Pose3d mount_pt) {
        super("LimelightV2(" + name + ")");
        m_name = name;
        m_ll = new Limelight(m_name, mount_pt);    
        m_gyro = RobotContainer.getRobotSpecs().getHeadingProvider();
    
        //check_pipelines();  // not detecting any config, forcing pipeline 0
        m_FieldTag_pipe = 0;
        m_ll.setPipelineIndex(m_FieldTag_pipe);  

        /*
         * LL4 has IMU, others don't but still support MT2 if you set the gyro
         * mode 0 - ignore LL4's IMU, must use external gyro
         * mode 1 - fuse LL4's IMU with given external gyro when you update it
         * mode 2 - use LL4's IMU for MT2 calc, must still initialize atleast once.
         */
        setIMUMode(m_imu_mode);
        disableLED();
        setUse_MT2(true); 

        // callback when we reset the gyro
        AllianceAwareGyroReset.AddRotationCallback(this::setRobotOrientation);
        // always start the LL watcher
        //this.new LimelgihtWatcher();  not implemented yet
    }

    void check_pipelines() {
        // dump existing config, get default pipes for retro and mt1/2
        for (int idx = 0; idx <= 9; idx++) {
            m_ll.setPipelineIndex(idx);
            Limelight.flushNT();
            sleep(20); // not sure if we need time to change
            String cfg = m_ll.getCurrentPipelineType();
            String msg = String.format("LL %s pipeID = %d  cfg= %s", m_name, idx, cfg);
            System.out.println(msg);

            // pick configured pipelines - configured via webpage
            if (cfg.equals("pipe_color") && m_retro_pipe < 0) {
                m_retro_pipe_default = m_retro_pipe = idx;
            }
            // use first configured april tag pipeline ad default and active.
            if (cfg.equals("pipe_fiducial") && m_FieldTag_pipe < 0) {
                m_FieldTag_pipe_default = m_FieldTag_pipe = idx;
            }
        }
       
        // report default pipes
        String msg = String.format("LL '%s' FieldTag pipeID = %d", m_name, m_FieldTag_pipe);
        System.out.println(msg);
        msg = String.format("LL '%s' retro pipeID = %d", m_name, m_retro_pipe);
        System.out.println(msg);

        if (m_FieldTag_pipe < 0) {
            msg = String.format("!!!!!! WARNING NO FieldTag PIPE CONFIGURED for '%s'!!!!", m_name);
            DriverStationErrors.reportWarning(msg, false);
        } else {
            setPipelineIndex(m_FieldTag_pipe);        
        }
    }

    @Override
    public void periodic() {
        // read LL values
        m_mt1 = null;
        m_mt2 = null;
        retro = null;
        m_imu_data = null;
        m_mt1_valid = false;
        m_mt1_valid = false;
        m_reject_update = true;
        boolean mt1_reject_update = false;
        boolean mt2_reject_update = false;

        // mode 0||1 - needs a regular gyro update
        if (m_imu_mode == IMUMode.EXTERNAL_SEED_INTERNAL || 
            m_imu_mode == IMUMode.EXTERNAL && 
            m_gyro != null) {
            setRobotOrientation(m_gyro.getHeading());
        }

        // Retro seem exclusive of FieldTags because of pipeline switch needed
        // Reflective Interface
        if (m_use_retro) {
           retro = new Retro(m_ll);
        } else {
            // MT1
            if (m_use_mt1) {
                m_mt1 = m_ll.getPoseEstimate(MT1);                
                m_mt1_valid = m_mt1.isValid();
                mt1_reject_update = !m_mt1_valid ||
                                    (m_mt1.rawFiducials[0].ambiguity > 0.7) ||    //mt1 only
                                    (m_mt1.rawFiducials[0].getDistanceToCamera() > 3.0);   //mt1 only                                      
            }
            // MT2 can be used with MT1, TODOstill true 2027??
            if (m_use_mt2) {
                //new behavior 2026, no longer returns null, instead 0 filled object.
                m_mt2 = m_ll.getPoseEstimate(MT2);
                m_mt2_valid = m_mt2.isValid();
                mt2_reject_update = !m_mt2_valid;
            }
            // warning if using both mt1&2, a bad mt2 could block a good mt1 or vice-versa
            // if this is a problem, parse the specific mt<n> object in your use.
            m_reject_update = (mt1_reject_update) || 
                              (mt2_reject_update) ||
                              (Math.abs(m_gyro.getYawRate()) > 720.0);
        }
        
        // read IMU 
        if (m_use_imu) {
            m_imu_data = m_ll.getIMUData();
        }
    }

    @Override
    public boolean getRejectUpdate() {
        return m_reject_update;
    }

    @Override
    public boolean getTargetValid(){
        return m_mt1_valid || m_mt2_valid;
    }

    // pipelines
    @Override
    public void setPipelineIndex(int pipe) {
        m_pipe = pipe;
        m_ll.setPipelineIndex( m_pipe);
    }

    @Override
    public int getPipelineIndex() {
        int c_pipe = m_ll.getCurrentPipelineIndex();
        if (c_pipe != m_pipe) {
            // TODO test this 2027
            // helpers uses different tables for setting and geting, this tests the behavoir.
            // if this never happens, we can remove the code and use iLimelight impl directly
            System.out.format("LLV2 c_pipe= %d differs from interal m_pipe= %d",c_pipe, m_pipe);
            m_pipe = c_pipe;
        }
        return m_pipe;
    }

    //Override the MT pipeline, set it if mt is active. Caller should save returned pipe id.
    @Override
    public int setMTPipeline(int new_mt_pipe) {
        int old = m_FieldTag_pipe;
        m_FieldTag_pipe = new_mt_pipe;
        if (m_use_mt1 || m_use_mt2)
            m_ll.setPipelineIndex(new_mt_pipe);
        return old;
    } 

    //Override the retro pipeline, set it if mt is active. Caller should save returned pipe id.
    @Override
    public int setRetroPipeline(int new_retro_pipe) {
        int old = m_retro_pipe;
        m_retro_pipe = new_retro_pipe;
        if (m_use_retro)
            m_ll.setPipelineIndex(new_retro_pipe);
        return old;
    } 

    @Override
    public void resetDefaultPipelines() {
        setRetroPipeline(m_retro_pipe_default);
        setMTPipeline(m_FieldTag_pipe_default);
    }

    // Retro or FieldTag modes
    @Override
    public void setUseRetro(boolean use_retro) {
        m_use_retro = use_retro;
        if (m_use_retro) {
            m_use_mt1 = false;  //disable MT usage
            m_use_mt2 = false;
            m_use_retro = use_retro;
            m_ll.setPipelineIndex(m_retro_pipe);
        }
        else{
            // return to FieldTag pipe
            setUse_MT2(true);
        }
    }

    @Override
    public boolean getUseRetro(){
        return m_use_retro;
    }

    // Access Retro data
    @Override
    public boolean getRetroValid(){
        return (retro != null) ? retro.valid : false;        
    }

    @Override
    public Retro getRetro(){
        return retro;
    }

    // MT1
    public boolean getMT1Valid() {
        return m_mt1_valid;
    }

    @Override
    public PoseEstimate getMt1() {
        return m_mt1;
    }

    // MT2
    public boolean getMT2Valid() {
        return m_mt2_valid;
    }

    @Override
    public PoseEstimate getMt2() {
        return m_mt2;
    }

    // mt1 & mt1 flags
    @Override
    public boolean getUse_MT1() {
        return m_use_mt1;
    }

    @Override
    public void setUse_MT1(boolean use_mt1) {
        m_use_mt1 = use_mt1;
        if (m_use_mt1 || m_use_mt2)
            setPipelineIndex(m_FieldTag_pipe);
    }

    @Override
    public boolean getUse_MT2() {
        return m_use_mt2;
    }

    @Override
    public void setUse_MT2(boolean use_mt2) {
        m_use_mt2 = use_mt2;
        if (m_use_mt1 || m_use_mt2)
            setPipelineIndex(m_FieldTag_pipe);
    }

    // Field and Tags 
    @Override
    public void setField(Field field) {
        m_field = field;
        var tags = m_field.getTags();
        m_all_tag_ids = setTargetTags(tags); // save all field tags for reset
    }

    @Override
    public Field getField() {
        return m_field;
    }

    @Override
    public int[] setTargetTags(List<FieldTag> tags) {
        var target_ids = new int[tags.size()];
        for (int i = 0; i < tags.size(); i++)
            target_ids[i] = tags.get(i).getID();

        return setTargetTags(target_ids);
    }

    @Override
    public int[] setTargetTags(int[] tag_ids) {
        m_ll.setFiducialIDFiltersOverride(tag_ids);
        m_target_ids = tag_ids;
        return m_target_ids;
    }

    @Override
    public int[] getTargetTags() {
        return m_target_ids;
    }

    @Override
    public int[] resetTargetTags() {
        if (m_all_tag_ids == null) {
            DriverStationErrors.reportWarning(m_name + " needs a field set to use tags.", true);
            return null;
        }
        setTargetTags(m_all_tag_ids);
        return m_all_tag_ids;
    }

    // LL4 IMU setting
    @Override
    //enables reading IMU data in the periodic m 
    public void setUseIMU(boolean use_imu){
        m_use_imu = use_imu;
    }

    @Override
    public boolean getUseIMU(){
        return m_use_imu;
    }

    @Override
    public IMUData getIMUData(){
        return m_imu_data;
    }

    @Override
    public void setRobotOrientation(Rotation2d heading) {
       m_ll.setRobotOrientation(heading.getDegrees(), true);
    }

    @Override
    public void enableLED() {        
        setLEDMode(LEDMode.FORCE_ON);        
    }

    @Override
    public void disableLED() {
        setLEDMode(LEDMode.FORCE_OFF);
    }

    @Override 
    public LEDMode setLEDMode(LEDMode mode){
        m_LedMode = mode;
        m_ll.setLEDMode(mode);
        return m_LedMode;
    }

    @Override 
    public LEDMode getLEDMode(){
        return m_LedMode;
    }

    @Override
    public boolean getLEDOn() {
        return m_LedMode == LEDMode.FORCE_ON ||
               m_LedMode == LEDMode.FORCE_BLINK;
    }

    @Override
    public void setIMUMode(IMUMode mode) {
        m_imu_mode = mode;
        m_ll.setIMUMode(mode);
    }

    @Override
    public IMUMode getIMUMode() {
       return m_imu_mode;
    }

    @Override
    public void lowPowerMode() {
       m_ll.setThrottle(LOW_POWER_FRAME_SKIP);
    }

    @Override
    public void normalPowerMode() {
       m_ll.setThrottle(0);
    }
  
    // handle Fiducials, used by cmds for turning/targeting to a tag
    @Override
    public FiducialTarget checkForTarget(int tagID) {
        FiducialTarget[] fiducialTargets = getFiducialTargets();
        for (int i=0; i < fiducialTargets.length; i++){
            if (fiducialTargets[i].fiducialId == tagID) {
                return fiducialTargets[i];

            }
        }
        return null;
    }
    
    @Override 
    public FiducialTarget[] getFiducialTargets() {
        var results = m_ll.getLatestResults();
        return results.fiducialTargets;
    }
    
    static void sleep(long ms) {
        try {
            Thread.sleep(ms);
        } catch (Exception e) {
        }
    }
}
