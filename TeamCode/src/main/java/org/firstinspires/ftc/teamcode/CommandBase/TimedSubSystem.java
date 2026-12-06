package org.firstinspires.ftc.teamcode.CommandBase;

import dev.weaponboy.nexus_command_base.Subsystem.SubSystem;

/**
 * Wraps a subsystem for the Scheduler and times its execute() into a LoopProfiler phase, so the loop log shows what each
 * subsystem costs per loop. Only init() and execute() are forwarded (all the scheduler uses).
 */
public final class TimedSubSystem extends SubSystem {
    private final SubSystem inner;
    private final LoopProfiler profiler;
    private final int phase;

    public TimedSubSystem(SubSystem inner, LoopProfiler profiler, int phase) {
        this.inner = inner;
        this.profiler = profiler;
        this.phase = phase;
    }

    @Override
    public void init() {
        inner.init();
    }

    @Override
    public void execute() {
        long t = System.nanoTime();
        inner.execute();
        profiler.recordDuration(phase, System.nanoTime() - t);
    }
}
