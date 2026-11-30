package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

@TeleOp
@Configurable
public class debug extends OpMode {

    public Servo flowerMech;
    public Servo flower;
    public DcMotorEx shooter;
    public DcMotorEx intake;
    public DcMotorEx transfer;
    public Servo gate;
    private TelemetryManager telemetryM;
    private VoltageSensor battery;

    public static double shooterSpeed = 0.0;
    @Override
    public void init() {
        intake = hardwareMap.get(DcMotorEx.class, "intakeMotor");
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);


        transfer = hardwareMap.get(DcMotorEx.class, "transferMotor");
        transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        transfer.setDirection(DcMotor.Direction.REVERSE);
        transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);


        shooter = hardwareMap.get(DcMotorEx.class, "shoota");

        shooter.setDirection(DcMotor.Direction.FORWARD);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        PIDFCoefficients shootaPID = new PIDFCoefficients(.9, 0, 0, 12);
        shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, shootaPID);

        gate = hardwareMap.get(Servo.class, "gateServo");

        flowerMech = hardwareMap.get(Servo.class, "flowerServo");
        flower = hardwareMap.get(Servo.class, "flower");
        flower.setDirection(Servo.Direction.REVERSE);
        telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();
        battery = hardwareMap.get(VoltageSensor.class, "Control Hub");
    }
    @Override
    public void loop(){
        shooter.setVelocity(shooterSpeed);
        telemetryM.addData("shooter rpm", shooter.getVelocity() * (60/28));
        telemetryM.addData("shooter target rpm", shooterSpeed * (60/28));
        telemetryM.addData("battery voltage", battery.getVoltage());
        telemetryM.update();
    }
}
