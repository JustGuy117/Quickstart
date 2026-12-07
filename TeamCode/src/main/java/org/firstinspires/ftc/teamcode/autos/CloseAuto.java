package org.firstinspires.ftc.teamcode.autos;

import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robotConstats;


import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;


@Disabled
public class CloseAuto extends OpMode {
    robotConstats rConstats = new robotConstats();

    public OpModeStorage.Team team;


    private Follower follower;

    private final PoseFactory poseFactory;
    private final Pose start;
    private final Pose path1;
    private final Pose point2Start;
    private final Pose point2;
    private final Pose point3;
    private final Pose point4;

    public CloseAuto(OpModeStorage.Team team) {
        this.team = team;

        if (team == OpModeStorage.Team.BLUE) {
            this.poseFactory = PoseFactory.degrees();
        }
        else {
            this.poseFactory = PoseFactory.degrees().mirrorX(70.75).mirrorY(70.75);
        }

        this.start = poseFactory.of(106.3917, 131.7621, 270);
        this.path1 = poseFactory.of(84.2194, 116.6268, 270);
        this.point2Start = poseFactory.of(84.2194, 116.6268, 270);
        this.point2 = poseFactory.of(119.067, 117.3974, 270);
        this.point3 = poseFactory.of(118.7536, 47.0527, -90.2553);
        this.point4 = poseFactory.of(133.5071, 47.2521, -179.2256);
    }



    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, path1()),
                shooterOn(),
                shooterFire(),
                shooterStop(),
                follow(follower, path2()),
                follow(follower, path3()),
                follow(follower, path4())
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

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    private Command shooterOn() {
        return sequential(
                instant(() -> {
                    rConstats.shooterOn(true);
                    rConstats.callUpdate();
                }),
                waitMs(5000)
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
    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.line(point2, point3).tangent();
    }

    public Path path4() {
        return Paths.line(point3, point4).reverseTangent();
    }
}
