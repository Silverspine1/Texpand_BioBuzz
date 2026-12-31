package org.firstinspires.ftc.teamcode.CommandBase;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.CommandBase.NewCode.AutoHandoff;
import org.firstinspires.ftc.teamcode.CommandBase.NewCode.subsystems.Drive.Drivebase.DriveBase;
import org.firstinspires.ftc.teamcode.CommandBase.NewCode.subsystems.Intake.Transfer;
import org.firstinspires.ftc.teamcode.CommandBase.NewCode.subsystems.Intake.intakeHardware_doubleBot;
import org.firstinspires.ftc.teamcode.CommandBase.NewCode.subsystems.shooter.ShooterController;
import org.firstinspires.ftc.teamcode.CommandBase.NewCode.subsystems.Drive.Localisation.Odometry;
import org.firstinspires.ftc.teamcode.CommandBase.NewCode.subsystems.Drive.Pathing.PathLog;
import org.firstinspires.ftc.teamcode.CommandBase.NewCode.subsystems.vision.VisionSubsystem;

import dev.weaponboy.nexus_command_base.OpmodeEX.Scheduler;
import dev.weaponboy.nexus_command_base.Subsystem.SubSystem;

import java.util.List;

public abstract class OpModeEX extends OpMode {
    public intakeHardware_doubleBot IntakeHardware = new intakeHardware_doubleBot(this);

    public Odometry odometry = new Odometry(this);
    public Transfer transfer = new Transfer(this);
    public ShooterController shooterController = new ShooterController(this);
    public DriveBase driveBase = new DriveBase(this);
    /** Vision collect (camera + ball map + path to the balls). The camera runs in fastvision; this only drives the collect planner. */
    public VisionSubsystem vision = new VisionSubsystem(this);

    // ── Profiler (declared before the scheduler: the scheduler's subsystems are timed through it) ──
    public final LoopProfiler profiler = new LoopProfiler();

    /** Every subsystem's execute() is timed into its own profiler phase (sched_*), see LoopLog / loop_log.csv. */
    private final Scheduler scheduler = new Scheduler(this,
            new SubSystem[] {
                    timed(odometry, LoopProfiler.SCHED_ODOMETRY),
                    timed(transfer, LoopProfiler.SCHED_TRANSFER),
                    timed(IntakeHardware, LoopProfiler.SCHED_INTAKE),
                    timed(shooterController, LoopProfiler.SCHED_SHOOTER),
                    timed(driveBase, LoopProfiler.SCHED_DRIVE),
                    timed(vision, LoopProfiler.SCHED_VISION)});

    private SubSystem timed(SubSystem s, int phase) {
        return new TimedSubSystem(s, profiler, phase);
    }

    List<LynxModule> allHubs;

    public ElapsedTime autoTime = new ElapsedTime();

    public ElapsedTime timer = new ElapsedTime();
    public ElapsedTime telemetryTimer = new ElapsedTime();
    double lastTime;
    public double loopTime;

    public Gamepad currentGamepad1 = new Gamepad();
    public Gamepad lastGamepad1 = new Gamepad();

    public Gamepad currentGamepad2 = new Gamepad();
    public Gamepad lastGamepad2 = new Gamepad();

    public abstract void initEX();

    public abstract void loopEX();

    @Override
    public void init() {

        allHubs = hardwareMap.getAll(LynxModule.class);

        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        // Throttle telemetry transmission to 5 Hz (both explicit and SDK auto)
        telemetry.setMsTransmissionInterval(200);

        timer.reset();
        PathLog.start(getClass().getSimpleName());
        String txInfo = "";
        try {
            txInfo = "telemetryIntervalMs=" + telemetry.getMsTransmissionInterval();
        } catch (Throwable ignored) {
        }
        LoopLog.begin(getClass().getSimpleName(), profiler, txInfo);   // appends to /sdcard/FIRST/logs/loop_log.csv
        AutoHandoff.begin(isAuto());
        scheduler.init();
        initEX();
    }

    private boolean played;

    private boolean isAuto() {
        return getClass().isAnnotationPresent(Autonomous.class);
    }

    @Override
    public void start() {
        played = true;
        if (!isAuto()) AutoHandoff.used();
        shooterController.zeroTurretAtStart();   // the turret is assumed to point exactly forward at PLAY
        autoTime.reset();
        super.start();
    }

    @Override
    public void loop() {
        profiler.startTotalLoop(); // totalLoop start

        // ── Phase: bulkCacheClear ──
        profiler.startPhase();
        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }
        profiler.endPhase(LoopProfiler.BULK_CACHE_CLEAR);

        // ── Phase: gamepadCopy ──
        profiler.startPhase();
        lastGamepad1.copy(currentGamepad1);
        currentGamepad1.copy(gamepad1);
        lastGamepad2.copy(currentGamepad2);
        currentGamepad2.copy(gamepad2);
        profiler.endPhase(LoopProfiler.GAMEPAD_COPY);

        lastTime = timer.milliseconds();

        // ── Phase: schedulerExecute ──
        profiler.startPhase();
        scheduler.execute();
        profiler.endPhase(LoopProfiler.SCHEDULER_EXECUTE);

        // ── Phase: loopEX ──
        profiler.startPhase();
        loopEX();
        profiler.endPhase(LoopProfiler.LOOP_EX);

        // ── Phase: telemetry ──
        profiler.startPhase();
        loopTime = timer.milliseconds() - lastTime;
        profiler.update(telemetry);
        profiler.endPhase(LoopProfiler.TELEMETRY);
        IntakeHardware.shooterRPM = shooterController.RPM;

        // ── Record totalLoop ──
        profiler.endTotalLoop();
    }

    /**
     * Use this to write data to the log
     */
    @Override
    public void stop() {
        if (played && isAuto()) AutoHandoff.record(odometry, shooterController);
        odometry.stopReader();
        LoopLog.end();
        PathLog.stop();
    }
}