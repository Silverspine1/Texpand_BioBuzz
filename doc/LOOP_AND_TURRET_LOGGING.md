# Loop-time tracking and the turret track record

Everything is **append-only**: every run of an OpMode adds to the end of the files, nothing is overwritten. Pull them with

    adb pull /sdcard/FIRST/logs            (loop_log.csv, turret_log.csv, run_counter.txt)

and read them with `python tools/loop_log_report.py logs/loop_log.csv --turret logs/turret_log.csv` (`--list` shows all runs,
`--run N` picks one). A file past `LoopLogConfig.MAX_LOG_MB` (30) is renamed to `*.old` and restarted.

## 1. Loop time: `/sdcard/FIRST/logs/loop_log.csv`

Automatic for every OpMode that extends `OpModeEX` (Test_tele, ShotTuner, PathTuner, ManualShotTest, DirectionTest ...), and for
`TurretDualServoTest`, `RustOdoTuner`, `VisionTestTele`. Per loop it measures

| phase | what it is |
|---|---|
| `loopPeriod_startToStart` | start of one `loop()` to the start of the next = **how often the turret is updated** |
| `totalLoop_inside` / `outsideLoop_sdk_telemetrySend` | time inside your `loop()` / the rest of the period: the SDK, the **automatic telemetry send**, garbage collection |
| `bulkCacheClear`, `gamepadCopy`, `schedulerExec`, `loopEX`, `profilerTelemetry` | the `OpModeEX.loop()` steps |
| `sched_odometry`, `sched_transfer`, `sched_intake`, `sched_shooter`, `sched_drive`, `sched_vision` | each subsystem's `execute()` |
| `sh_encoderRead`, `sh_inputFilter`, `sh_flywheelVelRead`, `sh_plannerSolve`, `sh_flywheelWrite`, `sh_hoodWrite`, `sh_turretUpdate`, `battery_read` | inside the shooter subsystem |
| `tur_encoderRead`, `tur_controllerStep`, `tur_servoWrite`, `tur_log` | inside the turret controller (`DualServoTurret.update`) |
| `odo_pinpointUpdate`, `drv_motorWrite`, `pathlog_write`, `tele_build` | Pinpoint I2C read, drive motor writes, path log, building the Test_tele telemetry lines |
| `_unaccounted` | `loop()` time that none of the `OpModeEX` steps explains |

Rows: `RUN_START` (opmode, time, telemetry interval), `WINDOW` (every 5 s: avg, share of loops where the phase ran, p95/p99/max per
phase), `SPIKE` (a loop or a gap longer than 30 ms: **every phase over 0.2 ms in that one loop**, so a slow loop is explained),
`RUN_END` + `SUMMARY` (whole-run averages, biggest first, with the share of the period). Settings (Dashboard > LoopLogConfig, read at
OpMode start): `LOOP_LOG`, `WINDOW_S`, `SPIKE_MS`, `SPIKES_PER_WINDOW`, `MAX_LOG_MB`.

The report prints the ranking, what dominates the slow loops, and plain pointers (e.g. "45 % of the period is outside loop(): the telemetry
send"). Read it before changing anything: the 50 ms loop is one of (a) time outside `loop()`, (b) one expensive phase (the planner solve
runs every `solvePeriodMs`, the Pinpoint read, many hub commands per loop), (c) spikes.

**Time a section of your own code** (anywhere, no reference to the OpMode needed; does nothing when no log is running):

    long t = LoopProfiler.t();
    thing.setPosition(p);
    LoopProfiler.add(LoopProfiler.SH_HOOD_WRITE, t);       // or register your own phase on a LoopTrack

**Another OpMode** (not `OpModeEX`): three lines

    LoopTrack lt = LoopTrack.start("MyOpMode");                         // before the loop
    while (opModeIsActive()) { lt.loop(); ... }                         // top of every pass (lt.done() at the end of the pass separates inside / outside)
    lt.close();                                                         // after the loop, in finally

## 2. Turret track record: `/sdcard/FIRST/logs/turret_log.csv`

`DualServoTurret.update()` writes **one row per update** whenever the turret runs (any OpMode that uses `ShooterController`), plus `#` lines for
servo hand-overs and encoder lost / back; each run starts with `# RUN <n> <opmode> <time>`. Columns: `run,t_s,update_gap_ms,update_cost_ms,
loop_inside_ms,active,req_deg,target_deg,actual_deg,vel_dps,err_deg,profile_deg,servo1,servo2,enc_raw_deg,volts,enc_dead,bias_deg,handoffs,
tgt_age_ms,tgt_step_deg,tgt_calls,fault`.

* `update_gap_ms` is the turret's real update period. `tgt_age_ms` / `tgt_step_deg` / `tgt_calls` show how often and how far the **aim** is changed
  (`setTarget`): in the shooter the aim is only recomputed every `ShotControlTuning.solvePeriodMs` (50 ms by default), which by itself makes the
  turret move in 50 ms steps even when the loop is fast. The report flags both causes.
* Settings: `LoopLogConfig.TURRET_LOG` (on), `TURRET_LOG_EVERY` (1 = every update).

`TurretDualServoTest` keeps its own detailed log, `turret_dual_servo_log.csv` in the settings folder (`adb pull /sdcard/FIRST/settings/turret_dual_servo_log.csv`),
which now **appends** too (a `# RUN` line per run, header only when the file is new, 40 MB cap).

## Not verified on the robot

Written and compiled, tested on the PC with a synthetic loop (appending, spikes, report); not run on the Control Hub. The logging itself costs a little
(the turret row is timed as `tur_log`; the loop log writes only per window and per spike): check `tur_log` in the first log and turn `TURRET_LOG` off
if it is not small.
