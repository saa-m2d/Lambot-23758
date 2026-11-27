package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.util.Alliance;

@Autonomous(name = "Furby Auto FUERTE ROJO", group = "Competencia", preselectTeleOp = "Furby TeleOp ROJO")
public class StrongRedAuto extends FurbyAuto {
    @Override
    protected Alliance alliance() {
        return Alliance.RED;
    }

    @Override
    protected boolean strong() {
        return true;
    }
}
