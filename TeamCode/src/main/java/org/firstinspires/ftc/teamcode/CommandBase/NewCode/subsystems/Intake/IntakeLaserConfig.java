package org.firstinspires.ftc.teamcode.CommandBase.NewCode.subsystems.Intake;

import com.acmerobotics.dashboard.config.Config;

/**
 * The two laser digital sensors that replace centerSensor1 in intakeHardware_doubleBot (the sun triggered the IR one).
 * Names are read from the hardware map once, in init(), so change them in the Robot Configuration (or here) before INIT.
 */
@Config
public class IntakeLaserConfig {
    /** Robot Configuration names of the two lasers (Digital Device). */
    public static String LASER_1_NAME = "centerLaser1";
    public static String LASER_2_NAME = "centerLaser2";
}
