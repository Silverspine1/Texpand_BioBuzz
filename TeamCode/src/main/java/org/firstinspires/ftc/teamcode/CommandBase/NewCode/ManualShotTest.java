package org.firstinspires.ftc.teamcode.CommandBase.NewCode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.CommandBase.NewCode.subsystems.Intake.intakeHardware_doubleBot;
import org.firstinspires.ftc.teamcode.CommandBase.NewCode.subsystems.shooter.ShooterController.TurretDebugMode;
import org.firstinspires.ftc.teamcode.CommandBase.OpModeEX;

/*
 * Raw shooter consistency test: no aiming, no tracking, no fire gate.
 *
 *   gamepad 1
 *     right stick + triggers  drive, field-centric, as in the normal TeleOp
 *     RIGHT BUMPER            intake
 *     LEFT BUMPER             shoot (feed the balls into the flywheel)
 *     D-pad UP / DOWN         flywheel rpm + / - rpmStep (ManualShotTuning, 100)
 *     D-pad RIGHT / LEFT      hood position + / - hoodStep (0.002), in servo units
 *
 * The turret is held straight forward (angle 0) and the hood starts a hair above its bottom position.
 * Needs the turret calibration like every other OpMode that uses the turret (see Turret Dual Servo Test).
 * The screen shows the target and measured rpm and the rpm dip of the last shot, so repeat shots can be compared.
 */
@TeleOp(name = "Manual Shot Test", group = "Tuning")
public class ManualShotTest extends OpModeEX {

    private double rpm;
    private double hoodPos;

    private boolean wasFeeding = false;
    private int shots = 0;
    private double rpmAtFeedStart = 0, dipMin = 0, lastDip = Double.NaN, lastStartRpm = Double.NaN;

    @Override
    public void initEX() {
        odometry.setPose(ShooterTuning.startXcm, ShooterTuning.startYcm, ShooterTuning.startHeadingDeg);

        rpm = ManualShotTuning.startRpm;
        hoodPos = ShotControlTuning.hoodBottomPos + ManualShotTuning.hoodAboveBottom;

        shooterController.targeting = false;
        shooterController.manualShot = true;
        shooterController.manualRpm = rpm;
        ShotControlTuning.hoodDebug = true;           // the hood servo gets hoodDebugPos, nothing else moves it
        ShotControlTuning.hoodDebugPos = hoodPos;

        telemetry.addLine("Manual Shot Test: R bumper intake, L bumper shoot, D-pad up/down rpm, D-pad left/right hood.");
        telemetry.update();
    }

    @Override
    public void loopEX() {
        // ---- rpm and hood ----
        if (!lastGamepad1.dpad_up && currentGamepad1.dpad_up) rpm += ManualShotTuning.rpmStep;
        if (!lastGamepad1.dpad_down && currentGamepad1.dpad_down) rpm -= ManualShotTuning.rpmStep;
        rpm = Math.max(0, Math.min(ManualShotTuning.maxRpm, rpm));

        if (!lastGamepad1.dpad_right && currentGamepad1.dpad_right) hoodPos += ManualShotTuning.hoodStep;
        if (!lastGamepad1.dpad_left && currentGamepad1.dpad_left) hoodPos -= ManualShotTuning.hoodStep;
        hoodPos = Math.max(0.0, Math.min(1.0, hoodPos));

        // held every loop, so nothing else (a Dashboard edit, another OpMode's leftovers) can change the mode
        shooterController.targeting = false;
        shooterController.manualShot = true;
        shooterController.manualRpm = rpm;
        shooterController.turretDebugMode = TurretDebugMode.OFF;
        ShotControlTuning.hoodDebug = true;
        ShotControlTuning.hoodDebugPos = hoodPos;

        // ---- drive (the same call as the normal TeleOp) ----
        driveBase.driveFieldCentric(-(gamepad1.right_stick_y)/2.5, (gamepad1.right_stick_x)/2.5,
                (gamepad1.left_trigger - gamepad1.right_trigger)/2.5,
                odometry.Heading(), ShotControlTuning.blueAlliance, ShotControlTuning.fieldDriveOffsetDeg);
        IntakeHardware.Vertical = driveBase.vertical;

        // ---- intake / shoot ----
        boolean feeding = gamepad1.left_bumper;
        if (feeding) {
            IntakeHardware.State = intakeHardware_doubleBot.intakeState.transfering;
        } else if (gamepad1.right_bumper) {
            IntakeHardware.State = intakeHardware_doubleBot.intakeState.intaking;
        } else {
            IntakeHardware.State = intakeHardware_doubleBot.intakeState.off;
        }

        // rpm dip of each shot: the lowest measured rpm while the feed is held, against the rpm when it started
        if (feeding && !wasFeeding) {
            shots++;
            rpmAtFeedStart = shooterController.RPM;
            dipMin = shooterController.RPM;
        }
        if (feeding) {
            dipMin = Math.min(dipMin, shooterController.RPM);
        }
        if (!feeding && wasFeeding) {
            lastStartRpm = rpmAtFeedStart;
            lastDip = rpmAtFeedStart - dipMin;
        }
        wasFeeding = feeding;

        // ---- display ----
        telemetry.addData("flywheel target / measured rpm", "%.0f / %.0f   (error %+.0f)", rpm, shooterController.RPM, shooterController.RPM - rpm);
        telemetry.addData("flywheel ready (within " + ShooterTuning.flywheelReadyPercent + "%)", shooterController.flywheelReady());
        telemetry.addData("flywheel power", "%.2f", shooterController.flywheelPower);
        telemetry.addData("hood servo position", "%.3f   (bottom %.3f, top %.3f)", hoodPos, ShotControlTuning.hoodBottomPos, ShotControlTuning.hoodTopPos);
        telemetry.addData("turret", "held at 0: %s (angle %.1f deg)", shooterController.getTurretController().statusLine(), shooterController.getTurretAimDeg());
        telemetry.addData("shots fed", shots);
        telemetry.addData("last shot: rpm at start / dip", Double.isNaN(lastDip) ? "-" : String.format("%.0f / %.0f", lastStartRpm, lastDip));
        telemetry.addData("this shot: dip so far", feeding ? String.format("%.0f", rpmAtFeedStart - dipMin) : "-");
        telemetry.addData("intake ball count", IntakeHardware.Count);
        telemetry.addData("alliance (field-centric drive)", ShotControlTuning.blueAlliance ? "BLUE" : "RED");
        telemetry.addLine("R bumper intake | L bumper shoot | D-pad up/down rpm | D-pad right/left hood");
        telemetry.update();
    }
}
