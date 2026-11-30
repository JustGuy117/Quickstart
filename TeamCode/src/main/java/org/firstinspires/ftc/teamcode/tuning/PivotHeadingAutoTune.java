package org.firstinspires.ftc.teamcode.tuning;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;

/**
 * Automatically tunes the robot heading controller using the same Pedro
 * Pathing Follower + Pinpoint localizer used by teleTest.java.
 *
 * Run only on an open, flat floor with ample clearance around the robot.
 * Press B on gamepad 1 to abort. Driver Station Stop also aborts.
 */
@Autonomous(name = "Pivot Heading Auto Tune", group = "Tuning")
public class PivotHeadingAutoTune extends LinearOpMode {

    private static final double MAX_ROTATION_POWER = 0.42;
    private static final double TURN_DEGREES = 45.0;
    private static final double ANGLE_TOLERANCE_DEG = 2.0;
    private static final double VELOCITY_TOLERANCE_DPS = 8.0;
    private static final double TURN_TIMEOUT_SEC = 2.5;

    // Controller: output = kP * headingError - kD * angularVelocity.
    private static final double[] P_CANDIDATES =
            {0.0040, 0.0080, 0.0140};
    private static final double[] D_CANDIDATES =
            {0.0007, 0.0018, 0.0035};

    private Follower follower;
    private BufferedWriter csv;

    private double rotationSign = 1.0;
    private double bestP;
    private double bestD;
    private double bestScore = Double.POSITIVE_INFINITY;

    private static class TurnResult {
        double score;

        TurnResult(double score) {
            this.score = score;
        }
    }

    @Override
    public void runOpMode() throws InterruptedException {
        // Reuse the exact drivetrain + Pinpoint configuration from the team's
        // Pedro Pathing Constants class and teleTest.java.
        follower = Constants.create(hardwareMap);

        openLog();

        telemetry.addLine("PIVOT / HEADING AUTO TUNER");
        telemetry.addLine("Uses Pedro Pathing + the configured Pinpoint.");
        telemetry.addLine("Place robot on a flat, open floor.");
        telemetry.addLine("Keep at least 3 feet of clearance in every direction.");
        telemetry.addLine("Robot will rotate automatically by up to 45 degrees.");
        telemetry.addLine("Press START, then A to confirm. Press B to abort.");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) {
            safeStop();
            closeLog();
            return;
        }

        // Match teleTest.java, which sets the initial Pedro pose in start().
        follower.setPose(new Pose(0, 0, 0));
        follower.update();

        if (!waitForConfirmation()) {
            safeStop();
            closeLog();
            return;
        }

        try {
            telemetry.clearAll();
            telemetry.addLine("Letting Pinpoint / IMU settle. Keep robot still.");
            telemetry.update();

            if (!waitWhileUpdating(1200)) return;

            double startHeading = getHeading();
            telemetry.addLine("Checking rotational direction with a short pulse...");
            telemetry.update();

            // Detect the sign convention through the actual Follower + Pinpoint.
            applyRotation(0.14);
            sleep(300);
            safeStop();
            sleep(300);

            double afterPulse = getHeading();
            double directionDelta = wrapDegrees(afterPulse - startHeading);

            if (Math.abs(directionDelta) < 0.25) {
                telemetry.addLine("Could not detect rotation direction.");
                telemetry.addLine("Check Pinpoint readings, motor setup, and traction.");
                telemetry.update();
                return;
            }
            rotationSign = Math.signum(directionDelta);

            telemetry.addData("Direction pulse", "%.2f deg", directionDelta);
            telemetry.addData("Rotation sign", rotationSign);
            telemetry.addLine("Searching PD coefficients...");
            telemetry.update();

            optimizePD();

            if (!opModeIsActive() || gamepad1.b
                    || !Double.isFinite(bestScore)) {
                return;
            }

            telemetry.addLine("Validating best coefficients...");
            telemetry.addData("Best kP", bestP);
            telemetry.addData("Best kD", bestD);
            telemetry.addData("Best score", bestScore);
            telemetry.update();

            double validationScore = testCandidate(bestP, bestD, "VALIDATION");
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
            telemetry.addLine("Ready to test drivetrain rotation.");
            telemetry.addLine("Robot must be on a flat, open floor.");
            telemetry.addLine("Press A to begin; B to cancel.");
            telemetry.update();
            idle();
        }
        return opModeIsActive() && gamepad1.a && !gamepad1.b;
    }

    private boolean waitWhileUpdating(long milliseconds) throws InterruptedException {
        long start = System.nanoTime();
        while (opModeIsActive()
                && !gamepad1.b
                && (System.nanoTime() - start) < milliseconds * 1_000_000L) {
            follower.update();
            telemetry.addData("Pinpoint heading", "%.2f deg", getHeadingWithoutUpdate());
            telemetry.update();
            sleep(10);
        }
        return opModeIsActive() && !gamepad1.b;
    }

    private void optimizePD() throws InterruptedException {
        int candidate = 0;
        int total = P_CANDIDATES.length * D_CANDIDATES.length;

        for (double p : P_CANDIDATES) {
            for (double d : D_CANDIDATES) {
                if (!opModeIsActive() || gamepad1.b) {
                    safeStop();
                    return;
                }

                candidate++;
                telemetry.addData("Candidate", "%d / %d", candidate, total);
                telemetry.addData("Testing kP", p);
                telemetry.addData("Testing kD", d);
                telemetry.update();

                double score = testCandidate(p, d, "SEARCH");
                if (Double.isFinite(score) && score < bestScore) {
                    bestScore = score;
                    bestP = p;
                    bestD = d;
                }

                telemetry.addData("Candidate score", "%.4f", score);
                telemetry.addData("Best score", "%.4f", bestScore);
                telemetry.addData("Best kP / kD", "%.5f / %.5f", bestP, bestD);
                telemetry.update();
            }
        }
    }

    private double testCandidate(double kp, double kd, String label)
            throws InterruptedException {
        safeStop();
        sleep(350);

        double initialHeading = getHeading();
        TurnResult outbound = runTurn(
                wrapDegrees(initialHeading + TURN_DEGREES), kp, kd, label + "_OUT");
        if (!opModeIsActive() || gamepad1.b) return Double.NaN;

        sleep(250);
        TurnResult inbound = runTurn(initialHeading, kp, kd, label + "_BACK");
        safeStop();

        if (!Double.isFinite(outbound.score) || !Double.isFinite(inbound.score)) {
            return Double.NaN;
        }
        return (outbound.score + inbound.score) / 2.0;
    }

    private TurnResult runTurn(double targetHeading, double kp, double kd,
                               String label) throws InterruptedException {
        double previousHeading = getHeading();
        double filteredOmega = 0;
        double initialError = wrapDegrees(targetHeading - previousHeading);
        double maxOvershoot = 0;

        long start = System.nanoTime();
        long previousNanos = start;
        long settledSince = -1;
        double settlingTime = TURN_TIMEOUT_SEC;
        boolean settled = false;

        while (opModeIsActive() && !gamepad1.b
                && (System.nanoTime() - start) < TURN_TIMEOUT_SEC * 1e9) {

            follower.update();
            double heading = getHeadingWithoutUpdate();

            long now = System.nanoTime();
            double dt = (now - previousNanos) / 1e9;
            if (dt < 0.005) {
                idle();
                continue;
            }
            dt = Math.min(dt, 0.05);
            previousNanos = now;

            double headingDelta = wrapDegrees(heading - previousHeading);
            double omega = headingDelta / dt;
            filteredOmega = 0.35 * omega + 0.65 * filteredOmega;
            previousHeading = heading;

            double error = wrapDegrees(targetHeading - heading);
            double overshootNow = -Math.signum(initialError) * error;
            if (overshootNow > maxOvershoot) {
                maxOvershoot = overshootNow;
            }

            double output = kp * error - kd * filteredOmega;
            output = Range.clip(output, -MAX_ROTATION_POWER, MAX_ROTATION_POWER);
            follower.manual(0, 0, output * rotationSign);
            follower.update();

            if (Math.abs(error) <= ANGLE_TOLERANCE_DEG
                    && Math.abs(filteredOmega) <= VELOCITY_TOLERANCE_DPS) {
                if (settledSince < 0) {
                    settledSince = now;
                } else if ((now - settledSince) >= 250_000_000L) {
                    settled = true;
                    settlingTime = (now - start) / 1e9;
                    safeStop();
                    break;
                }
            } else {
                settledSince = -1;
            }

            log(label, targetHeading, heading, error, filteredOmega,
                    output, kp, kd);

            telemetry.addData("Test", label);
            telemetry.addData("Target", "%.2f deg", targetHeading);
            telemetry.addData("Heading", "%.2f deg", heading);
            telemetry.addData("Error", "%.2f deg", error);
            telemetry.addData("Angular velocity", "%.1f deg/s", filteredOmega);
            telemetry.addData("Rotation output", "%.3f", output);
            telemetry.addData("kP / kD", "%.5f / %.5f", kp, kd);
            telemetry.update();
            sleep(10);
        }

        safeStop();
        double finalHeading = getHeading();
        double finalError = Math.abs(wrapDegrees(targetHeading - finalHeading));

        if (!settled) {
            settlingTime = TURN_TIMEOUT_SEC;
        }

        // Lower score is better: settling time, overshoot, and final error.
        double score = settlingTime
                + 0.025 * maxOvershoot
                + 0.20 * finalError
                + (settled ? 0 : 2.0);

        log(label + "_END", targetHeading, finalHeading,
                wrapDegrees(targetHeading - finalHeading), 0,
                0, kp, kd);

        return new TurnResult(score);
    }

    private void applyRotation(double rotation) {
        follower.manual(0, 0, rotation * rotationSign);
        follower.update();
    }

    private double getHeading() {
        follower.update();
        return getHeadingWithoutUpdate();
    }

    private double getHeadingWithoutUpdate() {
        return Math.toDegrees(follower.pose().heading());
    }

    private double wrapDegrees(double angle) {
        while (angle > 180) angle -= 360;
        while (angle < -180) angle += 360;
        return angle;
    }

    private void openLog() {
        try {
            File dir = hardwareMap.appContext.getExternalFilesDir(null);
            if (dir != null) {
                if (!dir.exists()) dir.mkdirs();
                File file = new File(dir,
                        "PivotAutoTune_" + System.currentTimeMillis() + ".csv");
                csv = new BufferedWriter(new FileWriter(file));
                csv.write("phase,target_heading_deg,measured_heading_deg,error_deg,"
                        + "angular_velocity_deg_s,rotation_power,kP,kD\n");
                telemetry.addData("CSV", file.getAbsolutePath());
            }
        } catch (IOException e) {
            telemetry.addData("CSV error", e.getMessage());
        }
    }

    private void log(String phase, double target, double heading, double error,
                     double omega, double power, double kp, double kd) {
        if (csv == null) return;
        try {
            csv.write(String.format(java.util.Locale.US,
                    "%s,%.4f,%.4f,%.4f,%.4f,%.5f,%.7f,%.7f\n",
                    phase, target, heading, error, omega, power, kp, kd));
        } catch (IOException ignored) {
        }
    }

    private void saveResults(double validationScore) {
        try {
            File dir = hardwareMap.appContext.getExternalFilesDir(null);
            if (dir == null) return;
            File file = new File(dir, "PivotAutoTuneResults.txt");
            BufferedWriter out = new BufferedWriter(new FileWriter(file, false));
            out.write("Pivot Heading Auto Tune Results\n");
            out.write("Drive: Pedro Pathing Mecanum\n");
            out.write("Heading sensor: goBILDA Pinpoint via Constants.localizerConfig\n");
            out.write(String.format(java.util.Locale.US, "kP=%.8f\n", bestP));
            out.write(String.format(java.util.Locale.US, "kD=%.8f\n", bestD));
            out.write(String.format(java.util.Locale.US, "rotationSign=%.1f\n", rotationSign));
            out.write(String.format(java.util.Locale.US, "best_score=%.8f\n", bestScore));
            out.write(String.format(java.util.Locale.US, "validation_score=%.8f\n", validationScore));
            out.close();

            telemetry.addLine("RESULTS SAVED");
            telemetry.addData("File", file.getAbsolutePath());
            telemetry.addData("kP", bestP);
            telemetry.addData("kD", bestD);
            telemetry.addData("Direction sign", rotationSign);
            telemetry.update();
        } catch (IOException e) {
            telemetry.addData("Save error", e.getMessage());
            telemetry.update();
        }
    }

    private void safeStop() {
        if (follower != null) {
            follower.manual(0, 0, 0);
            follower.update();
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
