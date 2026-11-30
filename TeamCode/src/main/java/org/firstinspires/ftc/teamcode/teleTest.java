package org.firstinspires.ftc.teamcode;


import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.VoltageUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;
import com.qualcomm.robotcore.util.Range;

@Configurable
@TeleOp
public class teleTest extends OpMode {

    robotConstats rConstats = new robotConstats();

    public OpModeStorage.Team team;
    double vertical;
    double horizontal;
    double pivot;
    boolean fieldCentric = false;
    boolean hold = false;
    double[] stepsizes = {10.0, 1.0, 0.1, 0.001, 0.0001};
    int stepindex = 1;
    Pose blueRight = PoseFactory.degrees().of(84, 91, 0);
    Pose blueLeft = PoseFactory.degrees().mirrorY(70.75)
            .of(blueRight.x(), blueRight.y(), Math.toDegrees(blueRight.heading()));
    Pose redLeft = PoseFactory.degrees().mirrorX(70.75)
            .of(blueRight.x(), blueRight.y(), Math.toDegrees(blueRight.heading()));
    Pose redRight = PoseFactory.degrees().mirrorY(70.75)
            .of(redLeft.x(), redLeft.y(), Math.toDegrees(redLeft.heading()));
    Pose goal = blueRight;

    Pose resetPose = PoseFactory.degrees().of(8.5, 133, 90);
    Pose mirroredResetPose = PoseFactory.degrees().mirrorX(70.75).mirrorY(70.75)
            .of(resetPose.x(), resetPose.y(), Math.toDegrees(resetPose.heading()));
    public static double angleTolerance = 1;
    public static double KP = .014;
    public static double KD = .0007;
    double curTime = 0;
    double lastTime = 0;
    double lastError = 0;


    private Follower follower;

    panelsDrawing fieldDraw = new panelsDrawing();
    private TelemetryManager telemetryM;


    @Override
    public void init() {


        rConstats.init(hardwareMap);

        follower = Constants.create(hardwareMap);

        fieldDraw.init();
        telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();
    }

    @Override
    public void start(){
        follower.setPose(OpModeStorage.autonomousEndPose);
        follower.update();

        OpModeStorage.Team team = OpModeStorage.team;

        resetRuntime();
        curTime = getRuntime();
    }


    @Override
    public void loop() {

        if (gamepad1.touchpadWasPressed()) {
            if (team == OpModeStorage.Team.BLUE) team = OpModeStorage.Team.RED;
            else team = OpModeStorage.Team.BLUE;
        }

        if (gamepad1.bWasPressed()) {
            if (!rConstats.getFlowerMech()) {
                rConstats.flowerMechDown(true);
            } else {
                rConstats.flowerMechDown(false);
            }
        }


        if (gamepad1.dpadDownWasPressed()) {
            if (!rConstats.shooterOn) {
                rConstats.shooterOn(true);
            } else {
                rConstats.shooterOn(false);
            }
        }

        if (gamepad1.right_bumper) {
            rConstats.intakeOn(true);
        } else {
            rConstats.intakeOn(false);
        }
        rConstats.transferStaller();


        if (gamepad1.left_bumper) {
            rConstats.intakeOut();
        }

        if (gamepad1.right_trigger > .2) {
            rConstats.shooting(true);
        } else {
            rConstats.shooting(false);
        }

        if (team == OpModeStorage.Team.RED) {
            if (follower.pose().y() > 70.75) goal = redLeft;
            else goal = redRight;
        } else {
            if (follower.pose().y() > 70.75) goal = blueRight;
            else goal = blueLeft;
        }

        vertical = -gamepad1.left_stick_y;
        horizontal = -gamepad1.left_stick_x;
        pivot = -gamepad1.right_stick_x;

        double headingTrueDegree = Math.toDegrees(follower.pose().heading());


        double angleToTheGoal = Math.toDegrees(Math.atan2(goal.y() - follower.pose().y(), goal.x() - follower.pose().x()));

        double error = ((angleToTheGoal - headingTrueDegree + 540) % 360 + 360) % 360 - 180;
        //-----------------
        if (gamepad1.left_trigger > 0.2) {


            if (Math.abs(error) < angleTolerance) {
                pivot = 0;
            } else {
                double pTerm = error * KP;

                curTime = getRuntime();
                double DT = curTime - lastTime;
                double dterm = ((error - lastError) / DT) * KD;

                pivot = 1 * (Range.clip(pTerm + dterm, -0.7, 0.7));

                lastError = error;
                lastTime = curTime;
            }
        } else {
            lastError = 0;
            lastTime = getRuntime();
        }

        if (gamepad1.xWasPressed()) fieldCentric = !fieldCentric;
        if (gamepad1.yWasPressed()) hold = !hold;

        if (fieldCentric) {
            if (team == OpModeStorage.Team.BLUE) {
                vertical = -1 * vertical;
                horizontal = -1 * horizontal;
            }
            DrivePowers powers = ManualDrive.fieldCentric(vertical,horizontal,pivot, follower.pose().heading());
            if (hold) ManualDrive.driveOrHold(follower,powers);
            else follower.manual(powers);
        }
        else {
            if (hold) ManualDrive.driveOrHold(follower,vertical,horizontal,pivot);
            else follower.manual(vertical, horizontal, pivot);
        }




        if (gamepad1.startWasPressed()) {
            if (team == OpModeStorage.Team.BLUE) follower.setPose(resetPose);
            else follower.setPose(mirroredResetPose);
        }

        follower.update();
        rConstats.callUpdate();

        boolean Telemetry = true;
        if (gamepad1.shareWasPressed()) {
            if (Telemetry) Telemetry = false;
            else Telemetry = true;
        }
        if (Telemetry) {
            Pose robotPose = follower.pose();
            fieldDraw.updateFieldDraw(follower);


            //double curShootaPowwa = rConstats.shooter.getVelocity();
            //double shootaError = rConstats.shooterSpeed - curShootaPowwa;

            telemetry.addData("target powwa", rConstats.shooterController.getTargetRPM());
            telemetry.addData("current powwa", rConstats.shooterController.getCurrentRPM());
            telemetryM.addData("target powwa", rConstats.shooterController.getTargetRPM());
            telemetryM.addData("current powwa", rConstats.shooterController.getCurrentRPM());
            telemetryM.addData("Max Line", rConstats.shooterController.getTargetRPM() + 100);
            telemetryM.addData("Min Line", -50);
            telemetry.addData("shooter current", rConstats.shooterController.getMotorPower());
            telemetryM.addData("shooter current", rConstats.shooterController.getMotorPower());
            telemetry.addData("Error", rConstats.shooterController.getError());

            telemetryM.addData("Target RPM", rConstats.shooterController.getTargetRPM());
            telemetryM.addData("Current RPM", rConstats.shooterController.getCurrentRPM());
            telemetryM.addData("Motor Power", rConstats.shooterController.getMotorPower());
            telemetryM.addData("Error", rConstats.shooterController.getError());
            telemetryM.addData("Integral", rConstats.shooterController.getIntegral());
            telemetryM.addData("Battery", rConstats.shooterController.getBatteryVoltage());
            telemetryM.addData("Raw Velocity",
                    rConstats.shooterController.getCurrentVelocity());

            telemetryM.addData("Calculated RPM",
                    rConstats.shooterController.getCurrentRPM());

            telemetryM.addData("Controller Error",
                    rConstats.shooterController.getError());
            telemetry.addLine("-----------------------------------");
            telemetry.addData("step size", "%.4f (B Button)", stepsizes[stepindex]);
            telemetry.addLine("-----------------------------------");
            telemetry.addData("gate position", rConstats.gate.getPosition());
            telemetry.addData("intake speed", rConstats.intakePower);
            telemetry.addData("transfer speed", rConstats.transferPower);
            telemetry.addLine("-----------------------------------");
            telemetry.addData("transfer over current", rConstats.transfer.getCurrent(CurrentUnit.AMPS));
            telemetry.addData("Robot X", robotPose.x());
            telemetry.addData("Robot Y", robotPose.y());
            telemetry.addData("Robot Heading", Math.toDegrees(robotPose.heading()));
            telemetryM.addData("transfer over current", rConstats.transfer.getCurrent(CurrentUnit.AMPS));
            telemetryM.addData("Robot X", robotPose.x());
            telemetryM.addData("Robot Y", robotPose.y());
            telemetryM.addData("Robot Heading", Math.toDegrees(robotPose.heading()));
            telemetry.addData("pivot", pivot);
            telemetry.addLine("-----------------------------------");
            telemetry.addData("Current Team", team);
            telemetry.addData("Current Goal", goal);
            telemetry.addData("Drive Hold", hold);
            telemetry.addData("Drive FieldCentric", fieldCentric);
            telemetry.update();
            telemetryM.update();
        } else {
            telemetry.addLine("Telemetry is disabled, click the back button");
            telemetry.addData("Current Team", team);
            telemetry.update();
        }

    }
}




