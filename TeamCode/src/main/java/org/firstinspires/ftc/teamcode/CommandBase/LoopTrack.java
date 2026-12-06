package org.firstinspires.ftc.teamcode.CommandBase;

/**
 * Loop-time tracking for programs that are not OpModeEX (LinearOpModes, plain OpModes): the same loop_log.csv, the same
 * report. Three lines:
 * <pre>
 *   LoopTrack lt = LoopTrack.start("MyOpMode");            // before the loop
 *   while (opModeIsActive()) { lt.loop(); ... lt.begin(ph); ...; lt.end(ph); }   // ph = lt.phase("name")
 *   lt.close();                                                // after the loop (in finally)
 * </pre>
 * {@link #loop()} marks the start of every pass; the time between passes is the loop period. Phases are optional.
 * For OpMode.loop() programs call {@code lt.loop()} at the top of loop() and {@code lt.close()} in stop().
 */
public final class LoopTrack {
    private final LoopProfiler profiler = new LoopProfiler();
    private boolean inLoop;

    private LoopTrack() { }

    public static LoopTrack start(String opmodeName) {
        LoopTrack t = new LoopTrack();
        LoopLog.begin(opmodeName, t.profiler, "");
        return t;
    }

    /** Call once at the top of every pass of the loop. */
    public void loop() {
        if (inLoop) profiler.endTotalLoop();      // done() was not called: the pass is taken to last until now
        profiler.startTotalLoop();
        inLoop = true;
    }

    /**
     * Optional, at the end of a pass: separates the time spent in your code from the time between passes (SDK, telemetry
     * send), which then shows up as outsideLoop in the log. Without it the whole period counts as inside.
     */
    public void done() {
        if (inLoop) profiler.endTotalLoop();
        inLoop = false;
    }

    public int phase(String name) {
        return profiler.register(name);
    }

    public void begin(int phase) {
        profiler.begin(phase);
    }

    public void end(int phase) {
        profiler.end(phase);
    }

    public LoopProfiler profiler() {
        return profiler;
    }

    public void close() {
        if (inLoop) profiler.endTotalLoop();
        inLoop = false;
        LoopLog.end();
    }
}
