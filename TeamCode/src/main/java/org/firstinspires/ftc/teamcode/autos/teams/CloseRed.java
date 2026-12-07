package org.firstinspires.ftc.teamcode.autos.teams;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.autos.CloseAuto;

@Autonomous(name = "CloseRed", group = "Autonomous")
public class CloseRed extends CloseAuto {
    public CloseRed() {
        super(OpModeStorage.Team.BLUE);
    }
}