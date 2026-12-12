// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.lib2202.mechanism;

import org.wpilib.hardware.discrete.DigitalOutput;
import static org.wpilib.units.Units.Seconds;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;

/** Add your docs here. */

public class SignalLight implements Mechanism{

    public enum Color { 
        OFF(0),
        GREEN(1),
        BLUE(2),
        TURQUOISE(3),
        RED(4),
        YELLOW(5),
        MAGENTA(6),
        WHITE(7);

        final private int color;
        Color(int b) {
            this.color = b;
        }
       public int color() {return color;}
    }

    // DIO that drive the light, needs 3
    final DigitalOutput d0;
    final DigitalOutput d1;
    final DigitalOutput d2;
    
    public SignalLight(int dio1, int dio2, int dio3) {
        d0 = new DigitalOutput(dio1);
        d1 = new DigitalOutput(dio2);
        d2 = new DigitalOutput(dio3);
    }

    public void setLight(Color c){ 
        setLight(c.color());
    }

    public void setLight(int b) {
        d0.set((b & 0x01) != 0);
        d1.set((b & 0x02) != 0);
        d2.set((b & 0x04) != 0);
    }

    public Command getColorCommand(Color c) {
        return run(coroutine -> {
            setLight(c);
        }).named("Instant " + c + " Command");
    }

    public Command getDemoCommand() {
        return run(coroutine -> {
            int color = 0;
            while(true){
                color++;
                setLight(color);
                System.out.println("Color is " + color);
                coroutine.wait(Seconds.of(1));
            }
        }).named("Demo Light Command");
    }
}