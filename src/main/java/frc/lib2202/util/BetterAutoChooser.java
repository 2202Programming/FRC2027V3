// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.lib2202.util;

import java.util.HashMap;
import java.util.Map;

import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.tunable.Selectable;
import org.wpilib.tunable.Tunables;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.PathPlannerAuto;

import frc.demos.FieldConstants;

public class BetterAutoChooser {
    private static final boolean RIGHT_IS_FLIPPED = false;
    private static final String DEFAULT_NAME = "None";
    private static final String FLIP_PREFIX = "FLIP ";

    private static final double TRANSLATION_ERROR = 0.5; // meters
    private static final double ROTATION_ERROR = 0.1; // rotations

    private static Map<String, Pose2d> startingPoses = new HashMap<>();

    private static Selectable<Command> chooser = new Selectable<Command>();

    public static Selectable<Command> buildAutoChooser() {        
        
        chooser.addDefault(DEFAULT_NAME, Commands.none());
        Tunables.publish("Auto Chooser", chooser);        
        if (!AutoBuilder.isConfigured()) {
            return chooser;
        }

        for (String name : AutoBuilder.getAllAutoNames()) {
            if (name.startsWith(FLIP_PREFIX)) {
                // Make the flipped paths
                String remainder = name.substring(FLIP_PREFIX.length());
                registerAuto("Original " + remainder + " (Generated)", new PathPlannerAuto(name, RIGHT_IS_FLIPPED));
                registerAuto("Flipped " + remainder + " (Generated)", new PathPlannerAuto(name, !RIGHT_IS_FLIPPED));
            } else {
                registerAuto(name, new PathPlannerAuto(name));
            }
        }

        return chooser;
    }

    private static void registerAuto(String name, PathPlannerAuto auto) {
        chooser.add(name, auto.withName(name));
        Pose2d startingPose = auto.getStartingPose();
        if (startingPose != null) {
            startingPoses.put(name, startingPose);
        }
    }

    public static boolean checkPose(String autoName, Pose2d robotPose) {
        if (!startingPoses.containsKey(autoName)) {
            return false;
        }
        Pose2d start = startingPoses.get(autoName);
        Transform2d offset = allianceRelativeFlip(robotPose).minus(start);
        double xyError = offset.getTranslation().getNorm();
        double rotError = Math.abs(offset.getRotation().getRotations());
        return (xyError <= TRANSLATION_ERROR) && (rotError <= ROTATION_ERROR);
    }

    public static Pose3d allianceRelativeFlip(Pose3d pose) {
    if (MatchState.getAlliance().orElse(Alliance.BLUE).equals(Alliance.RED)) {
      return new Pose3d(
          FieldConstants.getFieldLength().minus(pose.getMeasureX()),
          FieldConstants.getFieldWidth().minus(pose.getMeasureY()),
          pose.getMeasureZ(),
          pose.getRotation().rotateBy(new Rotation3d(Rotation2d.PI)));
    } else {
      return pose;
    }
  }

    public static Pose2d allianceRelativeFlip(Pose2d pose) {
        return allianceRelativeFlip(new Pose3d(pose)).toPose2d();
    }
}
