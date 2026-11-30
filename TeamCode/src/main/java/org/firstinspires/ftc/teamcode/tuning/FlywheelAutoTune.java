package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;

/**
 * Open-loop characterization followed by a bounded PI-gain search for the
 * "shoota" motor. The controller is custom voltage-feedforward + PI using
 * RUN_WITHOUT_ENCODER and setPower().
 *
 * Run with the flywheel clear, guarded, and with NO game pieces in the feeder.
 * Press B on gamepad 1 to abort the routine. Driver Station Stop also aborts.
 */
@Autonomous(name = "Flywheel Auto Tune", group = "Tuning")
public class FlywheelAutoTune extends LinearOpMode {

    // Matches robotConstats.init(): hardware name "shoota", FORWARD direction.
    private static final String MOTOR_NAME = "shoota";

    // Existing project code treats the motor encoder as 28 ticks/revolution.
    // The controller itself uses SDK ticks/second and does not need this value.
    private static final double TICKS_PER_REV_FOR_DISPLAY = 28.0;

    private static final double MAX_SAFE_VELOCITY_TPS = 2550.0;
    private static final double MAX_CHARACTERIZATION_POWER = 0.55;
    private static final double MAX_CONTROLLER_POWER = 0.85;
    private static final double MAX_TARGET_ACCEL_TPS2 = 1800.0;

    private static final double[] CHARACTERIZATION_POWERS =
            {0.15, 0.25, 0.35, 0.45, 0.55};

    private static final double[] TEST_TARGETS_TPS =
            {1200.0, 2010.0, 1550.0};

    private static final double[] P_CANDIDATES =
            {0.00010, 0.00020, 0.00035, 0.00055, 0.00080};

    private static final double[] I_CANDIDATES =
            {0.0, 0.00001, 0.000025, 0.00005};

    private DcMotorEx flywheel;
    private VoltageSensor battery;
    private BufferedWriter csv;

    private double kS;
    private double kV;
    private double kA;

    private double bestP;
    private double bestI;
    private double bestScore = Double.POSITIVE_INFINITY;

    private static class Sample {
        double velocity;
        double acceleration;
        double voltage;
        double appliedPower;

        Sample(double velocity, double acceleration,
               double voltage, double appliedPower) {
            this.velocity = velocity;
            this.acceleration = acceleration;
            this.voltage = voltage;
            this.appliedPower = appliedPower;
        }
    }

    @Override
    public void runOpMode() throws InterruptedException {
        flywheel = hardwareMap.get(DcMotorEx.class, MOTOR_NAME);
        battery = hardwareMap.voltageSensor.iterator().next();

        flywheel.setDirection(DcMotor.Direction.FORWARD);
        flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheel.setPower(0);

        openLog("FlywheelAutoTune");

        telemetry.addLine("FLYWHEEL AUTO TUNER");
        telemetry.addLine("Motor: shoota | Custom setPower controller");
        telemetry.addLine("Remove all game pieces. Secure/guard the flywheel.");
        telemetry.addLine("The routine will spin the flywheel automatically.");
        telemetry.addLine("Press START, then press A to confirm.");
        telemetry.addLine("Press B at any time to abort.");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) {
            safeStop();
            closeLog();
            return;
        }

        if (!waitForConfirmation()) {
            safeStop();
            closeLog();
            return;
        }

        try {
            telemetry.clearAll();
            telemetry.addLine("Phase 1/3: Open-loop characterization");
            telemetry.update();

            List<Sample> samples = characterize();
            if (samples == null || samples.size() < 12 || !opModeIsActive() || gamepad1.b) {
                telemetry.addLine("Characterization aborted or insufficient data.");
                telemetry.update();
                return;
            }

            fitFeedforward(samples);

            telemetry.addData("kS (V)", "%.5f", kS);
            telemetry.addData("kV (V per tick/s)", "%.8f", kV);
            telemetry.addData("kA (V per tick/s^2)", "%.10f", kA);
            telemetry.addLine("Phase 2/3: Searching PI coefficients");
            telemetry.update();

            optimizePI();

            if (!opModeIsActive() || gamepad1.b || !Double.isFinite(bestScore)) {
                return;
            }

            telemetry.addLine("Phase 3/3: Validating best coefficients");
            telemetry.addData("Best kP", bestP);
            telemetry.addData("Best kI", bestI);
            telemetry.addData("Best score", bestScore);
            telemetry.update();

            double validationScore = runCandidate(bestP, bestI, "VALIDATION");
            if (Double.isFinite(validationScore)) {
                saveResults(validationScore);
            }
        } finally {
            safeStop();
            closeLog();
        }
    }

    private boolean waitForConfirmation() throws InterruptedException {
        while (opModeIsActive() && !gamepad1.a && !gamepad1.b) {
            telemetry.addLine("Ready to characterize flywheel.");
            telemetry.addLine("Press A to begin; B to cancel.");
            telemetry.addData("Battery voltage", "%.2f V", getBatteryVoltage());
            telemetry.update();
            idle();
        }
        return opModeIsActive() && gamepad1.a && !gamepad1.b;
    }

    private List<Sample> characterize() throws InterruptedException {
        List<Sample> samples = new ArrayList<>();
        double previousVelocity = flywheel.getVelocity();
        long previousNanos = System.nanoTime();

        for (double power : CHARACTERIZATION_POWERS) {
            if (!opModeIsActive() || gamepad1.b) {
                return null;
            }

            long stepStart = System.nanoTime();
            while (opModeIsActive()
                    && !gamepad1.b
                    && (System.nanoTime() - stepStart) < 850_000_000L) {

                flywheel.setPower(power);

                long now = System.nanoTime();
                double dt = (now - previousNanos) / 1e9;
                if (dt < 0.005) {
                    idle();
                    continue;
                }

                double velocity = flywheel.getVelocity();
                double acceleration = (velocity - previousVelocity) / dt;
                double voltage = getBatteryVoltage();

                if (Math.abs(velocity) > MAX_SAFE_VELOCITY_TPS) {
                    telemetry.addLine("SAFETY STOP: flywheel exceeded velocity limit.");
                    telemetry.update();
                    safeStop();
                    return null;
                }

                samples.add(new Sample(velocity, acceleration, voltage, power));
                log("CHAR", power, velocity, acceleration, voltage,
                        0, 0, 0);

                previousVelocity = velocity;
                previousNanos = now;

                telemetry.addData("Phase", "Characterization");
                telemetry.addData("Power", "%.2f", power);
                telemetry.addData("Velocity", "%.0f ticks/s", velocity);
                telemetry.addData("Approx RPM", "%.0f",
                        velocity * 60.0 / TICKS_PER_REV_FOR_DISPLAY);
                telemetry.addData("Battery", "%.2f V", voltage);
                telemetry.update();
                sleep(10);
            }
        }

        flywheel.setPower(0);
        long coastStart = System.nanoTime();
        while (opModeIsActive() && !gamepad1.b
                && Math.abs(flywheel.getVelocity()) > 100
                && (System.nanoTime() - coastStart) < 3_000_000_000L) {
            telemetry.addData("Coasting down", "%.0f ticks/s", flywheel.getVelocity());
            telemetry.update();
            sleep(20);
        }
        return samples;
    }

    /**
     * Least-squares fit:
     * applied motor voltage = kS*sign(velocity) + kV*velocity + kA*acceleration.
     * The fit uses measured battery voltage at each sample.
     */
    private void fitFeedforward(List<Sample> samples) {
        double[][] normal = new double[3][4];
        int used = 0;

        for (Sample s : samples) {
            if (Math.abs(s.velocity) < 80 || s.voltage < 8.0) {
                continue;
            }

            // Ignore implausible numerical acceleration spikes.
            double accel = Range.clip(s.acceleration, -30000, 30000);
            double[] x = {
                    Math.signum(s.velocity),
                    s.velocity,
                    accel
            };
            double y = s.appliedPower * s.voltage;

            for (int r = 0; r < 3; r++) {
                for (int c = 0; c < 3; c++) {
                    normal[r][c] += x[r] * x[c];
                }
                normal[r][3] += x[r] * y;
            }
            used++;
        }

        double[] fit = solve3x3(normal);
        if (used >= 20 && fit != null
                && Double.isFinite(fit[0])
                && Double.isFinite(fit[1])
                && Double.isFinite(fit[2])
                && fit[1] > 0) {
            kS = Range.clip(fit[0], 0, 4.0);
            kV = Range.clip(fit[1], 0.000001, 0.02);
            // Acceleration fits are noisy on encoder-derived data; disallow
            // a negative kA, which would produce destabilizing feedforward.
            kA = Range.clip(fit[2], 0, 0.01);
        } else {
            // Fallback: estimate kV from the highest-speed samples.
            double sum = 0;
            int count = 0;
            for (Sample s : samples) {
                if (s.velocity > 500 && s.voltage > 8) {
                    sum += (s.appliedPower * s.voltage) / s.velocity;
                    count++;
                }
            }
            kS = 0;
            kV = count > 0 ? Range.clip(sum / count, 0.000001, 0.02) : 0.002;
            kA = 0;
        }
    }

    private double[] solve3x3(double[][] a) {
        double[][] m = new double[3][4];
        for (int r = 0; r < 3; r++) {
            System.arraycopy(a[r], 0, m[r], 0, 4);
        }

        for (int col = 0; col < 3; col++) {
            int pivot = col;
            for (int r = col + 1; r < 3; r++) {
                if (Math.abs(m[r][col]) > Math.abs(m[pivot][col])) {
                    pivot = r;
                }
            }
            if (Math.abs(m[pivot][col]) < 1e-9) {
                return null;
            }
            double[] temp = m[col];
            m[col] = m[pivot];
            m[pivot] = temp;

            double divisor = m[col][col];
            for (int c = col; c < 4; c++) {
                m[col][c] /= divisor;
            }

            for (int r = 0; r < 3; r++) {
                if (r == col) continue;
                double factor = m[r][col];
                for (int c = col; c < 4; c++) {
                    m[r][c] -= factor * m[col][c];
                }
            }
        }
        return new double[]{m[0][3], m[1][3], m[2][3]};
    }

    private void optimizePI() throws InterruptedException {
        int candidateNumber = 0;
        int total = P_CANDIDATES.length * I_CANDIDATES.length;

        for (double p : P_CANDIDATES) {
            for (double i : I_CANDIDATES) {
                if (!opModeIsActive() || gamepad1.b) {
                    safeStop();
                    return;
                }

                candidateNumber++;
                telemetry.addData("Candidate", "%d / %d", candidateNumber, total);
                telemetry.addData("Testing kP", p);
                telemetry.addData("Testing kI", i);
                telemetry.update();

                double score = runCandidate(p, i, "SEARCH");
                if (Double.isFinite(score) && score < bestScore) {
                    bestScore = score;
                    bestP = p;
                    bestI = i;
                }

                telemetry.addData("Candidate score", "%.5f", score);
                telemetry.addData("Best score", "%.5f", bestScore);
                telemetry.addData("Best kP", bestP);
                telemetry.addData("Best kI", bestI);
                telemetry.update();
            }
        }
    }

    private double runCandidate(double kp, double ki, String label)
            throws InterruptedException {
        flywheel.setPower(0);

        // Allow a consistent low-speed starting condition between candidates.
        long coastStart = System.nanoTime();
        while (opModeIsActive() && !gamepad1.b
                && Math.abs(flywheel.getVelocity()) > 120
                && (System.nanoTime() - coastStart) < 2_500_000_000L) {
            sleep(20);
        }
        if (!opModeIsActive() || gamepad1.b) return Double.NaN;

        double totalError = 0;
        double totalTime = 0;
        double overshootPenalty = 0;
        double saturationTime = 0;

        for (int segment = 0; segment < TEST_TARGETS_TPS.length; segment++) {
            double target = TEST_TARGETS_TPS[segment];
            double commanded = flywheel.getVelocity();
            double integral = 0;
            double previousCommanded = commanded;
            long segmentStart = System.nanoTime();
            long previousNanos = segmentStart;

            while (opModeIsActive() && !gamepad1.b
                    && (System.nanoTime() - segmentStart) < 1_450_000_000L) {

                long now = System.nanoTime();
                double dt = (now - previousNanos) / 1e9;
                if (dt < 0.005) {
                    idle();
                    continue;
                }
                dt = Math.min(dt, 0.05);
                previousNanos = now;

                double maxChange = MAX_TARGET_ACCEL_TPS2 * dt;
                commanded += Range.clip(target - commanded, -maxChange, maxChange);
                double targetAcceleration = (commanded - previousCommanded) / dt;
                previousCommanded = commanded;

                double measured = flywheel.getVelocity();
                double error = commanded - measured;

                double candidateIntegral = integral + error * dt;
                double pidVoltage = kp * error + ki * candidateIntegral;
                double ffVoltage = kS * Math.signum(commanded)
                        + kV * commanded + kA * targetAcceleration;
                double requiredVoltage = ffVoltage + pidVoltage;
                double batteryVoltage = getBatteryVoltage();

                double rawPower = requiredVoltage / batteryVoltage;
                double power = Range.clip(rawPower, 0, MAX_CONTROLLER_POWER);

                // Conditional integration anti-windup.
                boolean pushingFurtherIntoSaturation =
                        (rawPower > MAX_CONTROLLER_POWER && error > 0)
                                || (rawPower < 0 && error < 0);
                if (!pushingFurtherIntoSaturation) {
                    integral = Range.clip(candidateIntegral, -30000, 30000);
                }

                flywheel.setPower(power);

                if (rawPower > MAX_CONTROLLER_POWER || rawPower < 0) {
                    saturationTime += dt;
                }

                // Score tracking error, with additional penalty for overshoot.
                totalError += Math.abs(target - measured) / Math.max(target, 1) * dt;
                totalTime += dt;
                if (measured > target * 1.08) {
                    overshootPenalty += (measured - target) / target * dt;
                }

                log(label, power, measured, targetAcceleration,
                        batteryVoltage, target, kp, ki);

                if (Math.abs(measured) > MAX_SAFE_VELOCITY_TPS) {
                    safeStop();
                    return Double.NaN;
                }

                telemetry.addData("Phase", label);
                telemetry.addData("Target", "%.0f ticks/s", target);
                telemetry.addData("Measured", "%.0f ticks/s", measured);
                telemetry.addData("Error", "%.0f", target - measured);
                telemetry.addData("Power", "%.3f", power);
                telemetry.addData("Battery", "%.2f V", batteryVoltage);
                telemetry.update();
                sleep(10);
            }

            if (!opModeIsActive() || gamepad1.b) {
                safeStop();
                return Double.NaN;
            }
        }

        flywheel.setPower(0);
        if (totalTime <= 0) return Double.NaN;

        // Saturation is penalized so a candidate that only "wins" by hitting
        // the power ceiling is less likely to be selected.
        return (totalError / totalTime)
                + 0.60 * (overshootPenalty / totalTime)
                + 0.50 * (saturationTime / totalTime);
    }

    private double getBatteryVoltage() {
        double v = battery.getVoltage();
        return (Double.isFinite(v) && v > 1.0) ? v : 12.0;
    }

    private void openLog(String prefix) {
        try {
            File dir = hardwareMap.appContext.getExternalFilesDir(null);
            if (dir != null) {
                if (!dir.exists()) dir.mkdirs();
                File file = new File(dir, prefix + "_" + System.currentTimeMillis() + ".csv");
                csv = new BufferedWriter(new FileWriter(file));
                csv.write("phase,power,velocity_ticks_per_sec,acceleration_ticks_per_sec2,"
                        + "battery_voltage,target_ticks_per_sec,kP,kI\n");
                telemetry.addData("CSV", file.getAbsolutePath());
            }
        } catch (IOException e) {
            telemetry.addData("CSV error", e.getMessage());
        }
    }

    private void log(String phase, double power, double velocity, double acceleration,
                     double voltage, double target, double kp, double ki) {
        if (csv == null) return;
        try {
            csv.write(String.format(java.util.Locale.US,
                    "%s,%.6f,%.3f,%.3f,%.3f,%.3f,%.8f,%.8f\n",
                    phase, power, velocity, acceleration, voltage, target, kp, ki));
        } catch (IOException ignored) {
        }
    }

    private void saveResults(double validationScore) {
        try {
            File dir = hardwareMap.appContext.getExternalFilesDir(null);
            if (dir == null) return;
            File file = new File(dir, "FlywheelAutoTuneResults.txt");
            BufferedWriter out = new BufferedWriter(new FileWriter(file, false));
            out.write("Flywheel Auto Tune Results\n");
            out.write("Motor: " + MOTOR_NAME + "\n");
            out.write("Mode: RUN_WITHOUT_ENCODER / custom setPower\n");
            out.write(String.format(java.util.Locale.US, "kS_V=%.8f\n", kS));
            out.write(String.format(java.util.Locale.US, "kV_V_per_tick_per_sec=%.10f\n", kV));
            out.write(String.format(java.util.Locale.US, "kA_V_per_tick_per_sec2=%.12f\n", kA));
            out.write(String.format(java.util.Locale.US, "kP_V_per_tick_per_sec=%.10f\n", bestP));
            out.write(String.format(java.util.Locale.US, "kI_V_per_tick_per_sec_sec=%.10f\n", bestI));
            out.write(String.format(java.util.Locale.US, "best_score=%.8f\n", bestScore));
            out.write(String.format(java.util.Locale.US, "validation_score=%.8f\n", validationScore));
            out.write("reference voltage is measured dynamically during operation\n");
            out.close();

            telemetry.addLine("RESULTS SAVED");
            telemetry.addData("File", file.getAbsolutePath());
            telemetry.addData("kS / kV / kA", "%.4f / %.8f / %.10f", kS, kV, kA);
            telemetry.addData("kP / kI", "%.8f / %.8f", bestP, bestI);
            telemetry.update();
        } catch (IOException e) {
            telemetry.addData("Save error", e.getMessage());
            telemetry.update();
        }
    }

    private void safeStop() {
        if (flywheel != null) {
            flywheel.setPower(0);
        }
    }

    private void closeLog() {
        if (csv != null) {
            try {
                csv.flush();
                csv.close();
            } catch (IOException ignored) {
            }
            csv = null;
        }
    }
}
