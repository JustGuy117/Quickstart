package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

/**
 * Custom flywheel velocity controller for FTC.
 *
 * Units:
 * - Target and measured velocity: encoder ticks/second
 * - kS: volts
 * - kV: volts / (ticks/second)
 * - kA: volts / (ticks/second^2)
 * - kP: volts / (ticks/second)
 * - kI: volts / ((ticks/second) * second)
 *
 * Call update() once per TeleOp loop after setting the target velocity.
 *
 * This controller uses RUN_WITHOUT_ENCODER + setPower(). It does NOT use
 * the REV hub's built-in RUN_USING_ENCODER velocity PIDF controller.
 *
 * IMPORTANT:
 * Supply the actual kS, kV, kA, kP, and kI values from FlywheelAutoTune.
 * The class intentionally does not invent default tuning coefficients.
 */
public class FlywheelController {

    // The existing project uses 28 encoder ticks per motor revolution
    // when converting the integrated encoder's ticks/second to RPM.
    private static final double TICKS_PER_REV = 28.0;

    private final DcMotorEx motor;
    private final VoltageSensor battery;

    private double kS;
    private double kV;
    private double kA;
    private double kP;
    private double kI;

    private double targetVelocity;
    private double commandedVelocity;
    private double integral;

    private double maxAcceleration = 1800.0; // ticks/second^2; matches tuner starting value
    private double maxPower = 0.85;           // matches tuner controller power ceiling
    private double integralLimit = 30000.0;   // integral of (ticks/second) * seconds

    private double lastPower;
    private double lastError;
    private double lastBatteryVoltage = 12.0;
    private double lastDt = 0.02;
    private long lastUpdateNanos;

    /**
     * Creates the controller and configures the motor for custom setPower control.
     *
     * Set the motor direction BEFORE constructing this class, or configure it
     * separately in your robot initialization. This constructor does not change
     * motor direction and does not reset the encoder.
     */
    public FlywheelController(
            DcMotorEx motor,
            VoltageSensor battery,
            double kS,
            double kV,
            double kA,
            double kP,
            double kI) {

        if (motor == null) {
            throw new IllegalArgumentException("Flywheel motor cannot be null.");
        }
        if (battery == null) {
            throw new IllegalArgumentException("Battery voltage sensor cannot be null.");
        }

        this.motor = motor;
        this.battery = battery;
        setGains(kS, kV, kA, kP, kI);

        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setPower(0.0);
    }

    /**
     * Sets all controller/feedforward coefficients.
     * Use the values saved by FlywheelAutoTune.
     */
    public void setGains(
            double kS,
            double kV,
            double kA,
            double kP,
            double kI) {

        this.kS = kS;
        this.kV = kV;
        this.kA = kA;
        this.kP = kP;
        this.kI = kI;

        integral = 0.0;
    }

    /** Sets target speed in encoder ticks/second (same units as getVelocity()). */
    public void setTargetVelocity(double ticksPerSecond) {
        targetVelocity = Math.max(0.0, ticksPerSecond);

        if (targetVelocity == 0.0) {
            commandedVelocity = 0.0;
            integral = 0.0;
            lastPower = 0.0;
            motor.setPower(0.0);
        }
    }

    /**
     * Convenience method if you prefer specifying the target in RPM.
     * Uses the project's existing 28 ticks/revolution conversion.
     */
    public void setTargetRPM(double rpm) {
        setTargetVelocity(Math.max(0.0, rpm) * TICKS_PER_REV / 60.0);
    }

    /**
     * Main control-loop method.
     * Call this once per TeleOp loop. Returns the motor power applied.
     */
    public double update() {
        if (targetVelocity <= 0.0) {
            motor.setPower(0.0);
            lastPower = 0.0;
            lastError = 0.0;
            lastUpdateNanos = System.nanoTime();
            return 0.0;
        }

        long now = System.nanoTime();
        double dt;

        if (lastUpdateNanos == 0L) {
            dt = 0.02;
        } else {
            dt = (now - lastUpdateNanos) / 1.0e9;
            // Protect the controller against long pauses or unusually fast loops.
            dt = Range.clip(dt, 0.001, 0.05);
        }
        lastUpdateNanos = now;
        lastDt = dt;

        double measuredVelocity = motor.getVelocity();

        // Slew-limit the internal target, matching the tuner architecture.
        double maxChange = maxAcceleration * dt;
        double previousCommandedVelocity = commandedVelocity;
        commandedVelocity += Range.clip(
                targetVelocity - commandedVelocity,
                -maxChange,
                maxChange
        );

        double targetAcceleration =
                (commandedVelocity - previousCommandedVelocity) / dt;

        double error = commandedVelocity - measuredVelocity;
        lastError = targetVelocity - measuredVelocity;

        double candidateIntegral = integral + error * dt;

        // Feedforward and PID are both calculated in volts.
        double feedforwardVoltage =
                kS * Math.signum(commandedVelocity)
                        + kV * commandedVelocity
                        + kA * targetAcceleration;

        double pidVoltage = kP * error + kI * candidateIntegral;
        double requiredVoltage = feedforwardVoltage + pidVoltage;

        double batteryVoltage = battery.getVoltage();
        if (!Double.isFinite(batteryVoltage) || batteryVoltage < 1.0) {
            batteryVoltage = 12.0;
        }
        lastBatteryVoltage = batteryVoltage;

        // Convert required motor voltage into the normalized setPower command.
        double rawPower = requiredVoltage / batteryVoltage;
        double clippedPower = Range.clip(rawPower, 0.0, maxPower);

        // Conditional integration anti-windup: don't integrate farther into
        // either the zero-power or maximum-power saturation limit.
        boolean pushingFurtherIntoSaturation =
                (rawPower > maxPower && error > 0.0)
                        || (rawPower < 0.0 && error < 0.0);

        if (!pushingFurtherIntoSaturation) {
            integral = Range.clip(
                    candidateIntegral,
                    -integralLimit,
                    integralLimit
            );
        }

        motor.setPower(clippedPower);
        lastPower = clippedPower;

        return clippedPower;
    }

    /**
     * Convenience overload: sets the target and calculates/applies output
     * in one call. Example: flywheel.update(1550).
     */
    public double update(double targetTicksPerSecond) {
        setTargetVelocity(targetTicksPerSecond);
        return update();
    }

    /** Immediately disables the motor and clears accumulated controller state. */
    public void stop() {
        targetVelocity = 0.0;
        commandedVelocity = 0.0;
        integral = 0.0;
        lastPower = 0.0;
        lastError = 0.0;
        lastUpdateNanos = 0L;
        motor.setPower(0.0);
    }

    /** Change the maximum commanded target acceleration in ticks/second^2. */
    public void setMaxAcceleration(double ticksPerSecondSquared) {
        if (ticksPerSecondSquared > 0.0) {
            maxAcceleration = ticksPerSecondSquared;
        }
    }

    /** Change the maximum positive motor power. Must be between 0 and 1. */
    public void setMaxPower(double power) {
        maxPower = Range.clip(power, 0.0, 1.0);
    }

    /** Change the absolute integral accumulator limit. */
    public void setIntegralLimit(double limit) {
        if (limit > 0.0) {
            integralLimit = limit;
            integral = Range.clip(integral, -integralLimit, integralLimit);
        }
    }

    // Read-only values useful for TeleOp telemetry.
    public double getTargetVelocity() {
        return targetVelocity;
    }

    public double getCommandedVelocity() {
        return commandedVelocity;
    }

    public double getCurrentVelocity() {
        return motor.getVelocity();
    }

    public double getError() {
        return lastError;
    }

    public double getMotorPower() {
        return lastPower;
    }

    public double getBatteryVoltage() {
        return lastBatteryVoltage;
    }

    public double getIntegral() {
        return integral;
    }

    public double getLastLoopDt() {
        return lastDt;
    }

    public double getCurrentRPM() {
        return motor.getVelocity() * 60.0 / TICKS_PER_REV;
    }

    public double getTargetRPM() {
        return targetVelocity * 60.0 / TICKS_PER_REV;
    }
}
