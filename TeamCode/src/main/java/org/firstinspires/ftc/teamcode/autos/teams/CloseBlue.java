package org.firstinspires.ftc.teamcode.autos.teams;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.autos.CloseAuto;
import org.firstinspires.ftc.teamcode.autos.NewAutoClose;

@Autonomous(name = "CloseBlue", group = "Autonomous")
public class CloseBlue extends NewAutoClose {
    public CloseBlue() {
        super(OpModeStorage.Team.BLUE);
    }
}
