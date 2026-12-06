package org.firstinspires.ftc.teamcode.CommandBase.NewCode;

import com.acmerobotics.dashboard.config.Config;

/** Live-editable from FTC Dashboard while "Manual Shot Test" runs. */
@Config
public class ManualShotTuning {
    /** Flywheel rpm the OpMode starts at, the step of one D-pad press, and the ceiling. */
    public static double startRpm = 4500.0;
    public static double rpmStep = 30;
    public static double maxRpm = 6000.0;

    /** The hood starts this far above its bottom position (servo units, 0..1), and moves by hoodStep per D-pad press. */
    public static double hoodAboveBottom = 0.02;
    public static double hoodStep = 0.0014
            ;
}
