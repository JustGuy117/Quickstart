package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;

public class OpModeStorage {
    public static Pose autonomousEndPose = new Pose(72, 72, 0);
    public enum Team {
        RED, BLUE, Null
    }
    public static Team team = Team.BLUE;
}
