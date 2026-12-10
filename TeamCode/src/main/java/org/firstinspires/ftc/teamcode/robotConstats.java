package org.firstinspires.ftc.teamcode;


import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
@Configurable
public class robotConstats {


    public DcMotorEx shooter;
    public DcMotorEx intake;
    public DcMotorEx transfer;
    public Servo gate;
    public FlywheelController shooterController;
    boolean shooterOn;
    public static double shooterSpeed = 2100;
    double intakePower;
    public static double intakeShootingSpeed = .5;
    public static double intakeSpeed = 1;
    public static double intakeOutSpeed = -.7;
    double transferPower;
    public static double transferSpeed = .85;
    public static double transferShootingSpeed = .4;
    public static double transferOutSpeed = -.7;
    double gatePos;
    public static double gateOpen = .25;
    public static double gateclose = .62;

    boolean transferStall;
    double SHOOTER_KS = 0.992;
    double SHOOTER_KV = 0.0048364;
    double SHOOTER_KA = 0.0000320537;
    double SHOOTER_KP = 0.05;
    double SHOOTER_KI = 0;


    public Servo flowerMech;
    public Servo flower;
    public static double flowerMDown = 0.34;
    public static double flowerMUp = .7;
    public static double rightFlowerOffset = -0.01;
    double flowerMCur = flowerMUp;

    public Servo LED;
    public double led;
    public double ledShoot = .48;
    public double ledNoShoot = .3;
    public double ledBlueTeam = .62;
    public double ledRedTeam = .279;
    public double ledLastTime;


    private Pose curPose = new Pose(0,0,0);
    public void init(HardwareMap hardwareMap) {
        intake = hardwareMap.get(DcMotorEx.class, "intakeMotor");
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);


        transfer = hardwareMap.get(DcMotorEx.class, "transferMotor");
        transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        transfer.setDirection(DcMotor.Direction.REVERSE);
        transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);


        shooter = hardwareMap.get(DcMotorEx.class, "shoota");

        shooter.setDirection(DcMotor.Direction.FORWARD);

        shooterController = new FlywheelController(
                shooter,
                hardwareMap.voltageSensor.iterator().next(),

                // Replace these with your Auto-Tuner results
                SHOOTER_KS,
                SHOOTER_KV,
                SHOOTER_KA,
                SHOOTER_KP,
                SHOOTER_KI
        );


        gate = hardwareMap.get(Servo.class, "gateServo");

        LED = hardwareMap.get(Servo.class, "led");

        flowerMech = hardwareMap.get(Servo.class, "flowerServo");
        flower = hardwareMap.get(Servo.class, "flower");
        flower.setDirection(Servo.Direction.REVERSE);
    }

    public void intakeOn(boolean on) {
        if (on) {
            intakePower = intakeSpeed;
            transferPower = transferSpeed;
        }
        else {
            intakePower = 0.0;
            transferPower = 0.0;
            transferStall = false;
        }
    }
    public void transferStaller() {
        if (transfer.getCurrent(CurrentUnit.AMPS) > 3.5 || transferStall) {
            transferPower = .1;
            transferStall = true;
        }
    }
    public void intakeOut() {
        intakePower = intakeOutSpeed;
        transferPower = transferOutSpeed;
    }
    public void flowerMechDown(boolean down) {
        if (down) {
            flowerMCur = flowerMDown;
        }
        else {
            flowerMCur = flowerMUp;
        }
        flowerMech.setPosition(flowerMCur);
    }
    public boolean getFlowerMech() {
        if (flowerMCur == flowerMDown) {
            return true;
        }
        else return false;
    }

    public void shooting(boolean on) {
        if (on) {
            gatePos = gateOpen;
            intakePower = intakeShootingSpeed;
            transferPower = transferShootingSpeed;
        }
        else {
            gatePos = gateclose;
        }
    }

    public void shooterOn(boolean on) {
        shooterOn = on;
    }
    public void ledShoot(boolean on) {
        if (on) led = ledShoot;
        else led = ledNoShoot;
    }
    public void ledTeam(OpModeStorage.Team team, double curTime) {
        if (team == OpModeStorage.Team.BLUE) led = ledBlueTeam;
        else led = ledRedTeam;
        LED.setPosition(led);
        ledLastTime = curTime;
    }
    public void ledUpdate(double runTime) {
        if (ledLastTime + 1 < runTime) LED.setPosition(led);
    }
    public void ledInitTeam(OpModeStorage.Team team) {
        if (team == OpModeStorage.Team.BLUE) led = ledBlueTeam;
        else led = ledRedTeam;
        LED.setPosition(led);
    }

    public void callUpdate() {
        intake.setPower(intakePower);
        transfer.setPower(transferPower);
        flowerMech.setPosition(flowerMCur);
        flower.setPosition(flowerMCur + rightFlowerOffset);
        gate.setPosition(gatePos);

        if (shooterOn) {
            shooterController.update(shooterSpeed);
        }
        else {
            shooterController.stop();
        }
    }
}
