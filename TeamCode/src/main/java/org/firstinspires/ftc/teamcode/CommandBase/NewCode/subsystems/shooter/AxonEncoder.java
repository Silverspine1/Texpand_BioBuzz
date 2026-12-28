package org.firstinspires.ftc.teamcode.CommandBase.NewCode.subsystems.shooter;


import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

public class AxonEncoder implements SetTurretAngle.Sensor {

    // Which way the turret turns when the ENCODER reading rises (+ = counter-clockwise from above). It is NOT the servo
    // direction: that is measured by the 'Turret Dual Servo Test' calibration (A). After moving or reversing the servos,
    // re-run the calibration first, and flip this only if the turret then still aims the wrong way.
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

    // External mode: the turret is driven by the two set-position servos (DualServoTurret), and the encoder dies while
    // its servo is switched off, so the turret angle and speed come from DualServoTurret, which keeps an estimate through
    // those gaps. Everything that reads getTurretAngle() / getVelocity() then gets the estimate.
    private boolean useExternal = false;
    private double externalAngle = 0, externalVelocity = 0;

    public void setExternal(double angleDeg, double velocityDegPerSec) {
        useExternal = true;
        externalAngle = angleDeg;
        externalVelocity = velocityDegPerSec;
    }

    public boolean isExternal() {
        return useExternal;
    }

    /** Call exactly once per loop. */
    public void UpdatePosition() {
        if (useExternal) return;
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
        if (useExternal) return externalAngle;
        return toTurretDegrees(totalPosition);
    }

    /** Turret velocity in degrees per second (the turret itself, not the servo). */
    public double getVelocity() {
        if (useExternal) return externalVelocity;
        return toTurretDegrees(degreesPerSecond);
    }

    public double getVoltage() {
        return encoder.getVoltage();
    }
    public double getRawDegrees() {
        return encoder.getVoltage() / maxVoltage * 360;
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
