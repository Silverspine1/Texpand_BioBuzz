package org.firstinspires.ftc.teamcode.CommandBase.NewCode.subsystems.Drive.Drivebase;

import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.TouchSensor;

import org.firstinspires.ftc.teamcode.CommandBase.LoopProfiler;
import org.firstinspires.ftc.teamcode.CommandBase.OpModeEX;

import dev.weaponboy.nexus_command_base.Commands.Command;
import dev.weaponboy.nexus_command_base.Commands.LambdaCommand;
import dev.weaponboy.nexus_command_base.Hardware.MotorEx;
import dev.weaponboy.nexus_command_base.Hardware.ServoDegrees;
import dev.weaponboy.nexus_command_base.Subsystem.SubSystem;
import org.firstinspires.ftc.teamcode.CommandBase.NewCode.subsystems.Drive.Pathing.PathLog;
import org.firstinspires.ftc.teamcode.CommandBase.NewCode.subsystems.Drive.Pathing.PathingValues;
import org.firstinspires.ftc.teamcode.CommandBase.NewCode.subsystems.Drive.Pathing.PathingUtility.PIDController;
import org.firstinspires.ftc.teamcode.CommandBase.NewCode.subsystems.Drive.Pathing.PathingUtility.RobotPower;

public class DriveBase extends SubSystem implements PathLog.Extras {

    public MotorEx LF = new MotorEx();
    public MotorEx RF = new MotorEx();
    public MotorEx RB = new MotorEx();
    public MotorEx LB = new MotorEx();


    public double speed = 1;
    public boolean engage = false;

    PIDController headingPID = new PIDController(0.025, 0, 0.0003);

    // Direct-drive (bare motor) protection. Per wheel, current ~ (power - speed)
    // as fractions of stall current / free speed. While a wheel is being slowed
    // (current against its motion) that braking current ramps up at
    // PathingValues.BRAKE_CURRENT_RATE and is capped at BRAKE_CURRENT_MAX - so
    // no shock, even from a 0-power BRAKE at full speed, yet the wheel
    // decelerates at constant current (much faster than passive BRAKE, whose
    // current dies with speed). Driving current and a stopped wheel are not
    // limited. Wheel speed is estimated with PathingValues.SPEED_PER_POWER_*.
    public boolean protectReversal = true;
    private final double[] brakeI = new double[4];
    private long lastShapeNanos = 0;
    public boolean odoVelocityRobotFrame = false;
    private final double[] wheelSpeed = new double[4];   // LF, RF, LB, RB fraction of full speed
    private final double[] wheelCmd = new double[4];     // before the braking ramp
    private final double[] wheelOut = new double[4];     // after it

    public double vertical;

    double turn;
    double strafe;

    public DriveBase(OpModeEX opModeEX) {
        registerSubsystem(opModeEX, driveCommand);
    }

    enum alliance_side {
        blue,
        red
    }
    alliance_side Alliance = alliance_side.blue;

    @Override
    public void init() {
        LF.initMotor("LF", getOpMode().hardwareMap);
        RF.initMotor("RF", getOpMode().hardwareMap);
        LB.initMotor("LB", getOpMode().hardwareMap);
        RB.initMotor("RB", getOpMode().hardwareMap);
        PathingValues.ensureLoaded();
        PathLog.setExtras(this);




    }



    @Override
    public void execute() {
        executeEX();
    }

    public Command drivePowers(double vertical, double strafe, double turn) {
        double[] in = toInternal(vertical, strafe, turn);
        this.vertical = in[0];
        this.strafe = in[1];
        this.turn = in[2];

        return driveCommand;

    }

    public Command drivePowers(RobotPower power) {
        return drivePowers(power.getVertical(), power.getHorizontal(), power.getPivot());
    }

    // ---- this robot's drive geometry: the ONLY two places to change for a different robot ----
    // Everything else (the wheel-speed estimate for the braking ramp, the tuner's read-back of the
    // powers the wheels got) is derived from these, so it can never disagree with the commands again.
    // (It did after the switch to this robot: the estimate kept the old pattern, so the braking ramp
    // clamped two of the four wheels while driving and the robot strafed off at high power.)

    /** Command convention (vertical +fwd, strafe +right, pivot Nexus sign) -> this robot's internal values. */
    private static double[] toInternal(double vertical, double strafe, double pivot) {
        return new double[]{-vertical, -strafe, pivot};
    }

    /** Internal values -> wheel commands {LF, RF, LB, RB} (before the motor direction flips). */
    private static void mix(double vertical, double strafe, double turn, double[] out) {
        out[0] = strafe + vertical - turn;
        out[1] = strafe - vertical + turn;
        out[2] = strafe - vertical - turn;
        out[3] = strafe + vertical + turn;
    }

    /** Wheel pattern (pre-flip) a pure unit command on one axis produces: 0 vertical, 1 strafe, 2 pivot. */
    private static double[] unitPattern(int axis) {
        double[] in = toInternal(axis == 0 ? 1 : 0, axis == 1 ? 1 : 0, axis == 2 ? 1 : 0);
        double[] w = new double[4];
        mix(in[0], in[1], in[2], w);
        return w;
    }

    private static final double[][] UNIT = {unitPattern(0), unitPattern(1), unitPattern(2)};
    private final double[] mixBuf = new double[4];

    LambdaCommand driveCommand = new LambdaCommand(
            () -> {
            },
            () -> {
                long start = System.nanoTime();
                double denominator = Math.max(1.0, Math.abs(vertical) + Math.abs(strafe) + Math.abs(turn));

                mix(vertical, strafe, turn, mixBuf);
                double lfT = (mixBuf[0] / denominator) * speed;
                double rfT = (mixBuf[1] / denominator) * speed;
                double lbT = (mixBuf[2] / denominator) * speed;
                double rbT = (mixBuf[3] / denominator) * speed;

                long now = System.nanoTime();
                double dt = lastShapeNanos == 0 ? 0.02 : Math.min(0.1, (now - lastShapeNanos) / 1e9);
                lastShapeNanos = now;
                double tl = PathingValues.SIDE_TRIM_LR, tf = PathingValues.SIDE_TRIM_FB;
                if (tl != 0 || tf != 0) {
                    lfT *= trim(1 - tl - tf);
                    rfT *= trim(1 + tl - tf);
                    lbT *= trim(1 - tl + tf);
                    rbT *= trim(1 + tl + tf);
                    double m = Math.max(Math.max(Math.abs(lfT), Math.abs(rfT)), Math.max(Math.abs(lbT), Math.abs(rbT)));
                    if (m > 1) { lfT /= m; rfT /= m; lbT /= m; rbT /= m; }
                }
                wheelCmd[0] = lfT; wheelCmd[1] = rfT; wheelCmd[2] = lbT; wheelCmd[3] = rbT;
                if (protectReversal) {
                    estimateWheelSpeeds();
                    lfT = shapeBraking(0, lfT, wheelSpeed[0], dt);
                    rfT = shapeBraking(1, rfT, wheelSpeed[1], dt);
                    lbT = shapeBraking(2, lbT, wheelSpeed[2], dt);
                    rbT = shapeBraking(3, rbT, wheelSpeed[3], dt);
                }

                wheelOut[0] = lfT; wheelOut[1] = rfT; wheelOut[2] = lbT; wheelOut[3] = rbT;
                double m0, m1, m2, m3;
                if (!engage) {
                    m0 = -lfT; m1 = rfT; m2 = -lbT; m3 = rbT;
                } else {
                    m0 = lfT; m1 = rfT; m2 = 0; m3 = 0;
                }
                long tMot = LoopProfiler.t();
                LF.update(m0);
                RF.update(m1);
                LB.update(m2);
                RB.update(m3);
                LoopProfiler.add(LoopProfiler.DRV_MOTOR_WRITE, tMot);
                ((OpModeEX) getOpMode()).profiler.recordDuration(LoopProfiler.DRIVE_BASE, System.nanoTime() - start);
            },
            () -> true);



    /** Wheel speeds in the same (pre sign-flip) space as lfT..rbT, as a fraction of full speed. */
    private void estimateWheelSpeeds() {
        OpModeEX op = (OpModeEX) getOpMode();
        double vx = op.odometry.getXVelocity();
        double vy = op.odometry.getYVelocity();
        double fwd, str;
        if (odoVelocityRobotFrame) {
            fwd = vx;
            str = vy;
        } else {
            double h = Math.toRadians(op.odometry.Heading());
            fwd = vy * Math.sin(h) + vx * Math.cos(h);
            str = vy * Math.cos(h) - vx * Math.sin(h);
        }
        // the command that would make the current motion (pivot < 0 turns heading up), mixed exactly like a command
        double wf = fwd / Math.max(1, PathingValues.SPEED_PER_POWER_FWD);
        double ws = str / Math.max(1, PathingValues.SPEED_PER_POWER_STR);
        double wp = -op.odometry.getHeadingVelocityDeg() / Math.max(1, PathingValues.SPEED_PER_POWER_TURN);
        for (int k = 0; k < 4; k++) wheelSpeed[k] = wf * UNIT[0][k] + ws * UNIT[1][k] + wp * UNIT[2][k];
    }

    /** Side-balance gain for one wheel, never more than MAX_SIDE_TRIM from 1. */
    private static double trim(double g) {
        double m = PathingValues.MAX_SIDE_TRIM;
        return Math.max(1 - m, Math.min(1 + m, g));
    }

    private double shapeBraking(int k, double cmd, double w, double dt) {
        w = Math.max(-1, Math.min(1, w));
        double i = cmd - w;
        if (Math.abs(w) < 0.02 || i * w >= 0) {
            brakeI[k] = 0;
            return cmd;
        }
        double mag = Math.min(Math.abs(i), Math.min(PathingValues.BRAKE_CURRENT_MAX, brakeI[k] + PathingValues.BRAKE_CURRENT_RATE * dt));
        brakeI[k] = mag;
        return Math.max(-1, Math.min(1, w - Math.signum(w) * mag));
    }

    private static final String[] LOG_NAMES = {
            "cmdLF", "cmdRF", "cmdLB", "cmdRB", "outLF", "outRF", "outLB", "outRB",
            "wLF", "wRF", "wLB", "wRB"};

    @Override
    public String[] names() {
        return LOG_NAMES;
    }

    /** Wheel commands before / after the braking ramp, and estimated wheel
     *  speed fractions, from the last drive execute (the PREVIOUS loop's command). */
    @Override
    public void values(double[] out) {
        for (int i = 0; i < 4; i++) {
            out[i] = wheelCmd[i];
            out[4 + i] = wheelOut[i];
            out[8 + i] = wheelSpeed[i];
        }
    }

    /** Forward / strafe / turn power the wheels were actually given in the last
     *  drive execute (after side trim and the braking ramp). Turn + = heading
     *  increasing. */
    public double[] appliedAxisPowers() {
        // project the wheel outputs on each axis' wheel pattern (the patterns are orthogonal)
        double[] c = new double[3];
        for (int a = 0; a < 3; a++) {
            double dot = 0, nn = 0;
            for (int k = 0; k < 4; k++) { dot += wheelOut[k] * UNIT[a][k]; nn += UNIT[a][k] * UNIT[a][k]; }
            c[a] = nn > 0 ? dot / nn : 0;
        }
        return new double[]{c[0], c[1], -c[2]};
    }

    /** Largest |wheel speed| fraction right now (for telemetry / tuning). */
    public double maxWheelSpeedFraction() {
        double m = 0;
        for (double w : wheelSpeed) m = Math.max(m, Math.abs(w));
        return m;
    }

    private final FieldDrive fieldDrive = new FieldDrive();

    /**
     * Field-centric drive (see {@link FieldDrive}): stick up = away from the driver across the field, whatever the robot's
     * heading. {@code turn} as in {@link #drivePowers(double, double, double)}.
     * (The old version passed its arguments in the order of an older drivePowers signature, so the right stick turned the
     * robot and the triggers strafed it, and it dropped any strafe under 0.2.)
     */
    public void driveFieldCentric(double stickUp, double stickRight, double turn, double headingDeg, boolean blue, double offsetDeg) {
        fieldDrive.solve(stickUp, stickRight, headingDeg, blue, offsetDeg);
        drivePowers(fieldDrive.vertical, fieldDrive.strafe, turn);
    }

}