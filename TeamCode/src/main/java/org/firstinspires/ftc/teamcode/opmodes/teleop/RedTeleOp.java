package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.util.Alliance;

@TeleOp(name = "Furby TeleOp ROJO", group = "Competencia")
public class RedTeleOp extends CompetitionTeleOp {
    @Override
    protected Alliance alliance() {
        return Alliance.RED;
    }
}
