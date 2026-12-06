"""Where does the loop time go?  Reads the append-only logs the robot writes (adb pull /sdcard/FIRST/logs) and prints a ranking.

    python tools/loop_log_report.py logs/loop_log.csv                      # the last run
    python tools/loop_log_report.py logs/loop_log.csv --run 7              # a specific run
    python tools/loop_log_report.py logs/loop_log.csv --list               # all runs
    python tools/loop_log_report.py logs/loop_log.csv --turret logs/turret_log.csv   # + how the turret is being updated

loop_log.csv columns: run,opmode,t_s,kind,loop,phase,avg_ms,active_avg_ms,active_pct,p95_ms,p99_ms,max_ms,calls,note
(see LoopLog.java). turret_log.csv: see TurretLog.java.
"""
import argparse
import csv
import statistics
from collections import defaultdict

TOP = {"totalLoop_inside", "loopPeriod_startToStart", "outsideLoop_sdk_telemetrySend", "_unaccounted", "_summary"}


def num(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return float("nan")


def read_csv(path):
    rows = []
    with open(path, newline="", encoding="utf-8", errors="replace") as f:
        for r in csv.reader(f):
            if not r or r[0].startswith("#") or r[0] == "run":
                continue
            rows.append(r)
    return rows


def list_runs(rows):
    runs = {}
    for r in rows:
        if len(r) < 14:
            continue
        k = int(r[0])
        d = runs.setdefault(k, dict(opmode=r[1], start="", windows=0, loops=0, period=float("nan"), hz=float("nan"), ended=False))
        if r[3] == "RUN_START":
            d["start"] = r[13][:19]
        if r[3] == "WINDOW" and r[5] == "_summary":
            d["windows"] += 1
        if r[3] == "RUN_END":
            d["ended"] = True
            d["loops"] = int(num(r[12]))
            d["period"] = num(r[6])
            d["hz"] = 1000.0 / d["period"] if d["period"] > 0 else float("nan")
    return runs


def phase_table(rows, run):
    """{phase: (avg_ms, share_of_period_pct, max_ms, p99_ms, calls)} from the run's SUMMARY rows, else from its WINDOW rows."""
    summ = {r[5]: r for r in rows if len(r) >= 14 and int(r[0]) == run and r[3] == "SUMMARY"}
    period = None
    out = {}
    if summ:
        period = num(summ["loopPeriod_startToStart"][6]) if "loopPeriod_startToStart" in summ else None
        for ph, r in summ.items():
            out[ph] = (num(r[6]), num(r[8]), num(r[11]), float("nan"), num(r[12]))
        return out, period, "whole run (SUMMARY)"
    wsum = defaultdict(lambda: [0.0, 0.0, 0.0, 0])        # sum(avg*loops), max, p99 max, loops
    loops_total = 0
    per_window_loops = {}
    for r in rows:
        if len(r) >= 14 and int(r[0]) == run and r[3] == "WINDOW" and r[5] == "_summary":
            per_window_loops[r[2]] = int(num(r[12]))
    for r in rows:
        if len(r) >= 14 and int(r[0]) == run and r[3] == "WINDOW" and r[5] != "_summary":
            n = per_window_loops.get(r[2], 0)
            w = wsum[r[5]]
            w[0] += num(r[6]) * n
            w[1] = max(w[1], num(r[11]))
            w[2] = max(w[2], num(r[10]))
            w[3] += n
    loops_total = sum(per_window_loops.values())
    for ph, (s, mx, p99, n) in wsum.items():
        avg = s / n if n else float("nan")
        out[ph] = (avg, float("nan"), mx, p99, float("nan"))
    period = out.get("loopPeriod_startToStart", (None,))[0]
    for ph in out:
        a = out[ph]
        out[ph] = (a[0], 100.0 * a[0] / period if period else float("nan"), a[2], a[3], a[4])
    return out, period, f"windows of an unfinished run ({loops_total} loops)"


def spike_report(rows, run):
    spikes = defaultdict(dict)
    for r in rows:
        if len(r) >= 14 and int(r[0]) == run and r[3] == "SPIKE":
            spikes[r[4]][r[5]] = num(r[6])
    if not spikes:
        return None
    dominant = defaultdict(list)
    kinds = defaultdict(int)
    for loop, ph in spikes.items():
        inside = ph.get("totalLoop_inside", 0)
        period = ph.get("loopPeriod_startToStart", 0)
        outside = ph.get("outsideLoop_sdk_telemetrySend", 0)
        parts = {k: v for k, v in ph.items() if k not in TOP and not k.startswith("sched_") and k not in ("schedulerExec", "loopEX", "sub_Turret_shooterExec", "sub_Drive", "sub_Odo", "sub_Intake", "sub_Limelight")}
        if outside > 0.6 * max(period, 1e-9) and outside > inside:
            kinds["OUTSIDE loop() (SDK / telemetry send / GC)"] += 1
            dominant["outsideLoop_sdk_telemetrySend"].append(outside)
        elif parts:
            k = max(parts, key=parts.get)
            if parts[k] >= 0.4 * inside:
                dominant[k].append(parts[k])
                kinds["inside: " + k] += 1
                continue
            kinds["inside, spread over several phases"] += 1
        else:
            kinds["inside, not explained by any phase (" + str(round(ph.get("_unaccounted", 0), 1)) + " ms unaccounted)"] += 1
    return len(spikes), kinds, dominant


def turret_report(path):
    rows = read_csv(path)
    if not rows:
        print("turret log is empty")
        return
    by_run = defaultdict(list)
    for r in rows:
        if len(r) >= 23:
            by_run[int(num(r[0]))].append([num(x) for x in r[:23]])
    print("\nTURRET LOG  %s   (one row per turret update; columns in TurretLog.java)" % path)
    print("%-5s %7s %8s | update gap ms: %6s %6s %6s %7s | cost ms %6s | aim: held %% / age p50 ms / step p50 deg | err deg sd" %
          ("run", "rows", "secs", "mean", "p50", "p95", "max", "mean"))
    for run, rs in sorted(by_run.items()):
        gaps = [r[2] for r in rs if r[2] == r[2]]
        cost = [r[3] for r in rs if r[3] == r[3]]
        ages = [r[19] for r in rs if r[19] == r[19]]
        steps = [abs(r[20]) for r in rs if r[21] > 0 and r[20] == r[20]]
        held = 100.0 * sum(1 for r in rs if r[21] == 0) / len(rs)
        err = [r[10] for r in rs if r[5] == 1 and r[10] == r[10]]
        if len(gaps) < 3:
            continue
        gs = sorted(gaps)
        p = lambda q: gs[min(len(gs) - 1, int(q * len(gs)))]
        print("%-5d %7d %8.1f | %24.1f %6.1f %6.1f %7.1f | %9.2f | %12.0f / %8.0f / %8.2f | %6.2f" %
              (run, len(rs), rs[-1][1], statistics.mean(gaps), p(0.5), p(0.95), gs[-1], statistics.mean(cost) if cost else float("nan"),
               held, statistics.median(ages) if ages else float("nan"), statistics.median(steps) if steps else float("nan"),
               statistics.pstdev(err) if len(err) > 2 else float("nan")))
        notes = []
        if p(0.5) > 25:
            notes.append("the turret is updated only every %.0f ms (loop too slow: see the loop log)" % p(0.5))
        if ages and statistics.median(ages) > 40:
            notes.append("the AIM (setTarget) is %.0f ms old on a typical update: stair-stepping - the planner solve period / loop rate" % statistics.median(ages))
        if held > 60:
            notes.append("%.0f%% of updates hold the same target (aim refreshed far less often than the servos are updated)" % held)
        if gs[-1] > 80:
            notes.append("worst gap %.0f ms (a loop stall; find it in the loop log SPIKE rows at the same time)" % gs[-1])
        for n in notes:
            print("        -> " + n)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("loop_log")
    ap.add_argument("--run", type=int)
    ap.add_argument("--list", action="store_true")
    ap.add_argument("--turret")
    a = ap.parse_args()
    rows = read_csv(a.loop_log)
    runs = list_runs(rows)
    if a.list or not runs:
        print("%-5s %-26s %-20s %8s %8s %8s %6s" % ("run", "opmode", "started", "windows", "loops", "avg ms", "Hz"))
        for k, d in sorted(runs.items()):
            print("%-5d %-26s %-20s %8d %8d %8.1f %6.0f %s" % (k, d["opmode"], d["start"], d["windows"], d["loops"], d["period"], d["hz"], "" if d["ended"] else "(not closed)"))
        if a.turret:
            turret_report(a.turret)
        return
    run = a.run if a.run is not None else max(runs)
    d = runs[run]
    table, period, src = phase_table(rows, run)
    print("RUN %d  %s  started %s   source: %s" % (run, d["opmode"], d["start"], src))
    if period:
        print("loop period %.2f ms  (%.0f Hz)   <- the turret's update rate is this" % (period, 1000.0 / period))
    inside = table.get("totalLoop_inside", (float("nan"),) * 5)[0]
    outside = table.get("outsideLoop_sdk_telemetrySend", (float("nan"),) * 5)[0]
    print("inside loop() %.2f ms, outside loop() %.2f ms (SDK + automatic telemetry send + GC)\n" % (inside, outside))
    print("%-34s %9s %9s %10s %9s" % ("phase", "avg ms", "% period", "max ms", "calls/loop"))
    order = sorted(table.items(), key=lambda kv: -(kv[1][0] if kv[1][0] == kv[1][0] else -1))
    for ph, (avg, share, mx, p99, calls) in order:
        if ph == "_summary":
            continue
        print("%-34s %9.3f %9.1f %10.2f %9.2f" % (ph, avg, share, mx, calls))
    sp = spike_report(rows, run)
    if sp:
        n, kinds, dom = sp
        print("\nSPIKES (loops or gaps longer than the threshold): %d logged" % n)
        for k, c in sorted(kinds.items(), key=lambda kv: -kv[1]):
            print("   %3d  %s" % (c, k))
        for ph, v in sorted(dom.items(), key=lambda kv: -len(kv[1])):
            print("        %-32s typical %.1f ms, worst %.1f ms" % (ph, statistics.median(v), max(v)))
    # plain-language pointers
    print()
    if period and outside == outside and outside > 0.25 * period:
        print("-> %.0f%% of the loop period is OUTSIDE loop(): the automatic telemetry send / SDK / garbage collection. Fewer telemetry lines, a longer"
              " setMsTransmissionInterval, no Dashboard telemetry while tuning, and less garbage in the loop are the levers." % (100 * outside / period))
    for ph, hint in (("tele_build", "building the telemetry strings is expensive: fewer / cheaper telemetry lines (String.format is slow on the hub)"),
                     ("sh_plannerSolve", "the shot planner solve is slow on the hub: it runs every solvePeriodMs and stalls those loops"),
                     ("odo_pinpointUpdate", "the Pinpoint I2C read takes this long every loop"),
                     ("sh_hoodWrite", "the hood servo is written every loop (a hub command each time): write only when it changes"),
                     ("tur_servoWrite", "turret servo commands (setPosition / PWM enable) per loop"),
                     ("sh_flywheelWrite", "flywheel motor power writes per loop"),
                     ("pathlog_write", "path logging to the file"),
                     ("sh_encoderRead", "analog encoder read: the bulk read lands in the first hardware read of a loop")):
        v = table.get(ph)
        if v and v[0] == v[0] and period and v[0] > 0.1 * period:
            print("-> %s costs %.1f ms per loop (%.0f%% of the period): %s" % (ph, v[0], 100 * v[0] / period, hint))
    if a.turret:
        turret_report(a.turret)


if __name__ == "__main__":
    main()
