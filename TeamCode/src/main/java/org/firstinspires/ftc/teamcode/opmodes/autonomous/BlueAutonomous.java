package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.util.Alliance;

@com.qualcomm.robotcore.eventloop.opmode.Disabled   // 2026-11-27: reemplazado por Auto FUERTE / DEBIL
@Autonomous(name = "Furby Auto AZUL (viejo)", group = "Competencia", preselectTeleOp = "Furby TeleOp AZUL")
public class BlueAutonomous extends BiobuzzAutonomous {
    @Override
    protected Alliance alliance() {
        return Alliance.BLUE;
    }
}
