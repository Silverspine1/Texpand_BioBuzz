package org.firstinspires.ftc.teamcode.CommandBase.NewCode;

import org.firstinspires.ftc.teamcode.CommandBase.NewCode.subsystems.Drive.Localisation.Odometry;
import org.firstinspires.ftc.teamcode.CommandBase.NewCode.subsystems.shooter.DualServoTurret;
import org.firstinspires.ftc.teamcode.CommandBase.NewCode.subsystems.shooter.ShooterController;

/**
 * What an auto leaves for the program after it: final pose, alliance and turret angle. Lives in memory, so switching the robot off
 * clears it. OpModeEX records it when an @Autonomous OpMode stops; it is used up when the next program is started with PLAY.
 */
public final class AutoHandoff {
    /** An auto that ended longer ago than this is not carried on from (the robot has probably been moved). */
    private static final double MAX_AGE_S = 120;
    /** Field centre line (cm): a start pose above it is in blue's half. */
    private static final double CENTRE_Y_CM = 179.5;

    private static boolean valid, blue, allianceFromAuto, forAuto;
    private static double x, y, heading;
    private static long endedNs;
    private static DualServoTurret.Snapshot turret;

    private AutoHandoff() {
    }

    /** At INIT of every program, before the hardware is set up. */
    public static void begin(boolean isAuto) {
        forAuto = isAuto;
        if (isAuto) {
            valid = false;
            allianceFromAuto = true;
        }
    }

    /** When an auto that was really run stops. */
    public static void record(Odometry o, ShooterController s) {
        if (o.isPosePending()) return;
        x = o.X();
        y = o.Y();
        heading = o.Heading();
        blue = ShotControlTuning.blueAlliance;
        turret = s.turretSnapshot();
        endedNs = System.nanoTime();
        valid = true;
    }

    /** At PLAY of a program that is not an auto. */
    public static void used() {
        valid = false;
        allianceFromAuto = false;
    }

    public static boolean available() {
        return !forAuto && valid && (System.nanoTime() - endedNs) / 1e9 < MAX_AGE_S;
    }

    public static DualServoTurret.Snapshot turret() {
        return available() ? turret : null;
    }

    /** An alliance left behind by an auto that is not being carried on from goes back to the one the start pose belongs to. */
    public static void dropStaleAlliance() {
        if (!forAuto && allianceFromAuto && !available()) ShotControlTuning.blueAlliance = startPoseIsBlue();
    }

    public static boolean startPoseIsBlue() {
        return ShooterTuning.startYcm > CENTRE_Y_CM;
    }

    /** Set pose and alliance from the auto. */
    public static void applyPose(Odometry o) {
        ShotControlTuning.blueAlliance = blue;
        o.setPose(x, y, heading);
    }
}
