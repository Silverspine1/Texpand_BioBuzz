package org.firstinspires.ftc.teamcode.CommandBase.NewCode.subsystems.shooter;


import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

public class AxonEncoder implements SetTurretAngle.Sensor {

    // Flip this one sign to reverse the turret angle AND velocity together (+ = counter-clockwise from above).
    public static final double TURRET_DIRECTION = -1;

    AnalogInput encoder;
    double maxVoltage = 3.3;
    double difference = 0;
    double previousAngle = 0;
    double totalPosition = 0;
    double gearRatio = 2.2093;
    double degreesPerSecond = 0;
    double velocityFilterGain = 0.3;
    ElapsedTime veloTimer = new ElapsedTime();

    double offset = 0;

    // The analog read occasionally returns one wild sample (logged: +-55 deg of turret for a single loop, only while
    // moving fast). At the 12 ms-50 ms loop times seen, a real step is at most ~40 servo deg, so anything past this is
    // dropped; a jump that persists is a real one (loop stall, re-zero) and is taken.
    static final double SPIKE_SERVO_DEG = 90;
    static final int SPIKE_CONFIRM_SAMPLES = 3;
    int spikeSamples = 0;

    public void setOffset(double offset) {
        previousAngle += offset - this.offset;
        this.offset = offset;
    }

    public void init(HardwareMap hardwareMap, String deviceName){
        encoder = hardwareMap.get(AnalogInput.class, deviceName);
        if (encoder.getMaxVoltage() > 0) {
            maxVoltage = encoder.getMaxVoltage();
        }
        previousAngle = getPosition();
        veloTimer.reset();
    }

    double getPosition(){
        return (encoder.getVoltage() / maxVoltage * 360) + offset;
    }

    /** Call exactly once per loop. */
    public void UpdatePosition() {
        double position = getPosition();
        difference = position - previousAngle;

        if (difference > 180) {
            difference -= 360;
        } else if (difference < -180) {
            difference += 360;
        }

        if (Math.abs(difference) > SPIKE_SERVO_DEG && spikeSamples < SPIKE_CONFIRM_SAMPLES - 1) {
            spikeSamples++;
            difference = 0;
            return;
        }
        spikeSamples = 0;

        double dt = veloTimer.nanoseconds() / 1e9;
        veloTimer.reset();
        if (dt > 0) {
            double rawVelocity = difference / dt;
            degreesPerSecond += velocityFilterGain * (rawVelocity - degreesPerSecond);
        }

        previousAngle = position;
        totalPosition += difference;
    }
    public void resetTurretAngle(){
        totalPosition = 0;
    }

    /**
     * Declares the turret's CURRENT position to be exactly straight forward (angle 0): zeroes the angle AND re-syncs the
     * last reading, so nothing the turret moved since init() is counted, and clears the velocity estimate.
     */
    public void zeroHere() {
        previousAngle = getPosition();
        totalPosition = 0;
        difference = 0;
        degreesPerSecond = 0;
        spikeSamples = 0;
        veloTimer.reset();
    }
    private double toTurretDegrees(double servoDegrees) {
        return TURRET_DIRECTION * servoDegrees / gearRatio;
    }

    /** Turret angle in degrees. */
    public double getTurretAngle(){
        return toTurretDegrees(totalPosition);
    }

    /** Turret velocity in degrees per second (the turret itself, not the servo). */
    public double getVelocity() {
        return toTurretDegrees(degreesPerSecond);
    }

    public double getVoltage() {
        return encoder.getVoltage();
    }
    public double getRawDegrees() {
        return encoder.getVoltage() / maxVoltage * 360;
    }
    /**
     * The encoder had no power (its servo's PWM was off) and its readings were garbage. Carry on from an estimated
     * total (servo deg, same frame as getTotalPosition), taking only the angle mod 360 from the real reading: the
     * new total is the one closest to the estimate that matches the reading. rawAtZero is getRawDegrees() at zero.
     */
    public void resyncNearest(double estimatedTotal, double rawAtZero) {
        double e = getRawDegrees() - rawAtZero - estimatedTotal;
        e -= 360.0 * Math.floor(e / 360.0);
        if (e > 180) e -= 360;
        totalPosition = estimatedTotal + e;
        previousAngle = getPosition();
        difference = 0;
        degreesPerSecond = 0;
        spikeSamples = 0;
        veloTimer.reset();
    }

    public double getGearRatio() {
        return gearRatio;
    }
    public double getTotalPosition() {
        return totalPosition;
    }
    public double getLastDifference() {
        return difference;
    }
}
