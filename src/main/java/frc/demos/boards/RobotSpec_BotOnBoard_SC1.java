package frc.demos.boards;

import static org.wpilib.units.Units.DegreesPerSecond;
import static org.wpilib.units.Units.FeetPerSecond;

import org.wpilib.hardware.power.PowerDistribution;
import org.wpilib.hardware.power.PowerDistribution.ModuleType;
import org.wpilib.tunable.Selectable;
import org.wpilib.command3.button.CommandNiDsPS4Controller;
import org.wpilib.command3.button.CommandXboxController;


import org.wpilib.command3.Command;
import frc.lib2202.builder.IRobotSpec;
import frc.lib2202.builder.RobotContainer;
import frc.lib2202.builder.RobotLimits;
import frc.lib2202.mechanism.hid.HID_Subsystem;
import frc.lib2202.builder.MechanismConfig;

import static frc.demos.Constants.PDP;


public class RobotSpec_BotOnBoard_SC1 implements IRobotSpec {
  // Bot On Board SystemCore
  // $env:serialnum = "SC-TBD"
  final MechanismConfig ssconfig = new MechanismConfig("BotOnBoard_SC1", "SC-TBD")
      // Add the subsystems or components use by this Bot-on-Board    
      // Bot-On-Board can always use controlers for test binding
       .add(HID_Subsystem.class, "DC", () -> {
        return new HID_Subsystem(0.3, 0.9, 0.05);
      })
      .add(PowerDistribution.class, "PDP", () -> {
        var pdp = new PowerDistribution(PDP.canPort, PDP.canID, ModuleType.CTRE);
        pdp.clearStickyFaults();
        return pdp;
      })
      
      // .add(Shooter.class, "ShooterRight", () ->{
      //   return new Shooter("ctre", CAN.ShooterIDRight, false); //opts: rev,ctre,multi
      // })
      // .add(Shooter.class, "ShooterLeft", () -> {
      //   return new Shooter("ctre", CAN.ShooterIDLeft);
      // })
      ;


  // Robot Speed Limits
  RobotLimits robotLimits = new RobotLimits(FeetPerSecond.of(15.0), DegreesPerSecond.of(180.0));

  public RobotSpec_BotOnBoard_SC1() {
    // add the specs to the ssconfig
    ssconfig.setRobotSpec(this);
  }

  // Required method that use the specs above

  @Override
  public RobotLimits getRobotLimits() {
    return robotLimits;
  }

  @SuppressWarnings("unused")
  @Override
  public void setBindings() {
    HID_Subsystem dc = RobotContainer.getMechanismOrNull("DC");
    if (dc == null ){
        // BOB doesn't need DC. Return early if DC doesn't exist
        System.out.println("Warning: DC doesn't exist not setting bindings");
      return;
    }

    // handle different binding based on controller type - this is a very incomplete example
    if (dc.DriverCmdController() instanceof CommandNiDsPS4Controller) {
      // CommandPS4Controller operator = (CommandPS4Controller)dc.Driver();
    } else {
      
      CommandXboxController driver = (CommandXboxController)dc.DriverCmdController();
      CommandXboxController operator = (CommandXboxController)dc.OperatorCmdController();
    }  
  
  }

  Selectable<Command> autoChooser;

  @Override
  public void setupRegisteredCommands() {
  
  }
  
  @Override
  public Selectable<Command> getChooser() { 
    return autoChooser;  //this is null, unlesse we setup autoChooser
  }

  @Override
  public void setDefaultCommands() {
   
  }
}