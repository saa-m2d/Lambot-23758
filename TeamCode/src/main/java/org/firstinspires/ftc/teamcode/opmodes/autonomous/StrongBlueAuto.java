package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.util.Alliance;

@Autonomous(name = "Furby Auto FUERTE AZUL", group = "Competencia", preselectTeleOp = "Furby TeleOp AZUL")
public class StrongBlueAuto extends FurbyAuto {
    @Override
    protected Alliance alliance() {
        return Alliance.BLUE;
    }

    @Override
    protected boolean strong() {
        return true;
    }
}
