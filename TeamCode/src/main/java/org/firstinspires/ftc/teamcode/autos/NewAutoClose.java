package org.firstinspires.ftc.teamcode.autos;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robotConstats;


@Disabled
public class NewAutoClose extends OpMode {
    robotConstats rConstats = new robotConstats();

    public OpModeStorage.Team team;


    private Follower follower;

    private final PoseFactory poseFactory;

    private final Pose start;
    private final Pose shootingPose;
    private final Pose moveUnder;
    private final Pose alignFlower;
    private final Pose flowerIntake;
    private final Pose flowerBackup;
    private final Pose shootingPoseFarStart;
    private final Pose shootingPoseFar;
    private final Pose moveRight;
    private final Pose moveUp;
    private final Pose movetoWall;
    private final Pose point10;

    public NewAutoClose(OpModeStorage.Team team) {
        this.team = team;

        if (team == OpModeStorage.Team.BLUE) {
            this.poseFactory = PoseFactory.degrees();
        }
        else {
            this.poseFactory = PoseFactory.degrees().mirrorX(70.75).mirrorY(70.75);
        }

        this.start = poseFactory.of(88, 136, 270);
        this.shootingPose = poseFactory.of(84, 125, 270);
        this.moveUnder = poseFactory.of(83.3122, 37.3871, 270);
        this.alignFlower  = poseFactory.of(94, 27, 270);
        this.flowerIntake = poseFactory.of(94, 17.2, 270);
        this.flowerBackup = poseFactory.of(93.9824, 26.3392, 270);
        this.shootingPoseFarStart = poseFactory.of(93.9824, 26.3392, 270);
        this.shootingPoseFar = poseFactory.of(84, 19, 90);
        this.moveRight = poseFactory.of(107.2894, 19.479, 90);
        this.moveUp = poseFactory.of(108.0751, 74.1819, 89.1771);
        this.movetoWall = poseFactory.of(132, 75.333, 90);
        this.point10 = poseFactory.of(132, 44.9207, 89.3607);




    }



    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                shooterOn(),
                follow(follower, shootingPose()),
                waitMs(2000),
                shooterFire(),
                shootingNot(),
                intakeOn(),
                flowerDown(),
                follow(follower, moveUnder()),
                follow(follower, alignFlower()),
                follow(follower, flowerIntake()),
                waitMs(2700),
                follow(follower, flowerBackup()),
                follow(follower, shootingPoseFar()),
                shooterFire(),
                shootingNot(),
                intakeOn(),
                flowerUp(),
                follow(follower, moveRight()),
                follow(follower, moveUp()),
                follow(follower, movetoWall()),
                follow(follower, path10()),
                shooterStop()

        );
    }

    @Override
    public void init() {


        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        rConstats.init(hardwareMap);

    }
    @Override
    public void start() {
        schedule(autoRoutine());
    }
    @Override
    public void loop() {




            follower.update();
            OpModeStorage.autonomousEndPose = follower.pose();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());

            }

            telemetry.update();
            rConstats.callUpdate();



    }
    @Override
    public void stop() {
        follower.update();
        OpModeStorage.autonomousEndPose = follower.pose();
        OpModeStorage.team = OpModeStorage.Team.BLUE;
    }

    public Path shootingPose() {
        return Paths.line(start, shootingPose).linear(start, shootingPose);
    }
    private Command shooterOn() {
        return sequential(
                instant(() -> {
                    rConstats.shooterOn(true);
                    rConstats.callUpdate();
                })
        );
    }
    private Command intakeOn() {
        return sequential(
                instant(() -> {
                    rConstats.intakeOn(true);
                    rConstats.callUpdate();
                })
        );
    }
    private Command intakeOff() {
        return sequential(
                instant(() -> {
                    rConstats.intakeOn(false);
                    rConstats.callUpdate();
                })
        );
    }
    private Command flowerUp() {
        return sequential(
                instant(() -> {
                    rConstats.flowerMechDown(false);
                    rConstats.callUpdate();
                })
        );
    }
    private Command flowerDown() {
        return sequential(
                instant(() -> {
                    rConstats.flowerMechDown(true);
                    rConstats.callUpdate();
                })
        );
    }
    private Command shooterFire() {
        return sequential(
                instant(() -> {
                    rConstats.shooting(true);
                    rConstats.callUpdate();
                }),
                waitMs(4000)
        );
    }
    private Command shootingNot() {
        return sequential(
                instant(() -> {
                    rConstats.shooting(false);
                    rConstats.callUpdate();
                })
        );
    }
    private Command shooterStop() {
        return sequential(
                instant(() -> {
                    rConstats.shooterOn(false);
                    rConstats.shooting(false);
                    rConstats.callUpdate();
                }),
                waitMs(100)
        );
    }
    public Path moveUnder() {
        return Paths.line(shootingPose, moveUnder).constant(moveUnder);
    }

    public Path alignFlower() {
        return Paths.line(moveUnder, alignFlower).constant(alignFlower);
    }

    public Path flowerIntake() {
        return Paths.line(alignFlower, flowerIntake).constant(flowerIntake);
    }

    public Path flowerBackup() {
        return Paths.line(flowerIntake, flowerBackup).constant(flowerBackup);
    }

    public Path shootingPoseFar() {
        return Paths.line(shootingPoseFarStart, shootingPoseFar).linear(shootingPoseFarStart, shootingPoseFar);
    }

    public Path moveRight() {
        return Paths.line(shootingPoseFar, moveRight).constant(moveRight);
    }

    public Path moveUp() {
        return Paths.line(moveRight, moveUp).tangent();
    }

    public Path movetoWall() {
        return Paths.line(moveUp, movetoWall).constant(movetoWall);
    }

    public Path path10() {
        return Paths.line(movetoWall, point10).reverseTangent();
    }

}
