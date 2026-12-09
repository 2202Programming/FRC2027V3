package frc.lib2202.mechanism.hid;

import java.lang.reflect.InvocationTargetException;

import org.wpilib.driverstation.HIDDevice;
import org.wpilib.driverstation.internal.DriverStationBackend;

public class util {
    
    public static String getControllerName(HIDDevice hid) {
        int stick = hid.getHID().getPort();
        String name = DriverStationBackend.getJoystickName(stick);
        return name;
    }

    public static String getControllerName(int stick) {
        String name = DriverStationBackend.getJoystickName(stick);
        return name;
    }

    public static Object isCommandController(Object obj){
        if (obj == null) return null;
        
        try {
            var method = obj.getClass().getMethod("getController");// (Class<?>[])null);
            Object controller = method.invoke(obj);
            return controller;
        } catch (NoSuchMethodException ex) {
        } catch (IllegalAccessException e) {            
        } catch (InvocationTargetException e) {
        }
        return null;
    }
}
