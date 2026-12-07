package org.firstinspires.ftc.teamcode.autos.teams;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.autos.CloseAuto;

@Autonomous(name = "CloseBlue", group = "Autonomous")
public class CloseBlue extends CloseAuto {
    public CloseBlue() {
        super(OpModeStorage.Team.BLUE);
    }
}
