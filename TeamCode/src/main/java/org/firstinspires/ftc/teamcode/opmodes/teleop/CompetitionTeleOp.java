package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.commands.AimAndShoot;
import org.firstinspires.ftc.teamcode.config.DriveConstants;
import org.firstinspires.ftc.teamcode.config.MechanismConstants;
import org.firstinspires.ftc.teamcode.subsystems.FlowerMechanism;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.MathUtil;
import org.firstinspires.ftc.teamcode.util.PoseStorage;

/*
 * TeleOp de competencia de Furby, para UN SOLO PILOTO (gamepad1). Hay uno por alianza:
 * "Furby TeleOp ROJO" y "Furby TeleOp AZUL".
 *
 * Lo automático: la torreta apunta sola a la CELL; el shooter se prepara solo en cuanto hay
 * objetivo; el tope solo deja pasar la pelota con la torreta apuntando y las RPM listas.
 * El piloto maneja, mete pelotas y aprieta R2.
 *
 * COLOCACIÓN AL EMPEZAR (si no viene del autónomo): robot quieto y alineado con las líneas del
 *   piso, girado 90° a la derecha de las CELLS: la flower (frente del robot) mira LEJOS del piloto y
 *   la torreta en home (90°) mira a las CELLS. Igual en las dos alianzas. Así el field-centric sabe dónde es "adelante"
 *   y la torreta sabe su ángulo (DriveConstants.START_ROTATION_RED_DEG / _BLUE_DEG y START_TURRET_DEG).
 *
 * CONTROL (REV: ✕ = A, ○ = B, □ = X, △ = Y, Options = Start, Share = Back)
 *   Stick izquierdo        mover (field-centric: adelante = lejos del piloto; sin Pinpoint, robot-centric)
 *   Stick derecho X        girar
 *   R2 (mantener)          DISPARAR
 *   R1                     intake: comer / apagar (un toque)
 *   L1                     intake: escupir / apagar (un toque; cambia directo entre comer y escupir)
 *   Share                  TIRO SEGURO: torreta fija al frente (0°), sin tracking, RPM de 52 in
 *                          (otra vez: regresa al automático)
 *   ○                      flower: abajo / arriba (empieza ARRIBA y ahí se queda hasta que se pida)
 *   △                      shooter: automático / apagado
 *   □                      apuntado automático: encendido / apagado
 *   Touchpad               ver toda la información (otra vez: pantalla corta)
 *   (2026-11-26: sin D-pad, ✕, Options, L2 ni búsqueda)
 *
 * LUZ DEL CONTROL: verde = listo para disparar, amarillo = apuntando o subiendo RPM,
 *   rojo = sin objetivo o fuera de rango, azul = shooter apagado.
 * VIBRA: solo 3 golpes al empezar el último minuto (las fallas se ven en la pantalla).
 */
public abstract class CompetitionTeleOp extends LinearOpMode {

    protected abstract Alliance alliance();

    /** Log del Driver Hub (la telemetría combinada con Panels no tiene log()). */
    org.firstinspires.ftc.robotcore.external.Telemetry.Log dsLog;

    /** Potencia de la torreta con el D-pad (fracción de la potencia manual máxima). */
    static final double DPAD_TURRET_POWER = 0.6;

    /** "Adelante" del piloto, dado el heading del robot colocado como al empezar. */
    double driverForwardFor(double robotHeading) {
        return robotHeading - Math.toRadians(DriveConstants.startRotationDeg(alliance()));
    }

    @Override
    public void runOpMode() {
        dsLog = telemetry.log();
        telemetry = new JoinedTelemetry(telemetry, PanelsTelemetry.INSTANCE.getFtcTelemetry());

        Alliance alliance = alliance();
        boolean fromAuto = PoseStorage.isFresh() && PoseStorage.alliance() == alliance;
        Robot robot = new Robot(hardwareMap, alliance, null, true,
                fromAuto ? PoseStorage.turretDeg() : DriveConstants.START_TURRET_DEG);
        double driverForward;
        if (fromAuto) {
            robot.localization.setPose(PoseStorage.pose());
            driverForward = PoseStorage.driverForwardHeading();
        } else {
            // El Pinpoint guarda la posición de la última prueba: se empieza de cero
            robot.localization.setPose(Pose.zero());
            driverForward = driverForwardFor(0);
        }
        PoseStorage.clear();

        // ---------- INIT ----------
        while (opModeInInit()) {
            robot.readInputs();
            robot.diagnostics.update(robot, 0);
            telemetry.addData("Alianza", alliance.label);
            telemetry.addData("Inicio", fromAuto ? "posición y torreta del autónomo"
                    : "flower lejos del piloto, torreta en home mirando a las CELLS (~90°)");
            robot.turret.addInitTelemetry(telemetry);
            robot.addCompactTelemetry(telemetry);
            telemetry.update();
        }
        if (isStopRequested()) {
            robot.stop();
            return;
        }

        // ---------- PLAY ----------
        ElapsedTime matchTimer = new ElapsedTime();
        boolean fieldCentric = true;
        boolean shooterAuto = true;
        Intake.Mode intakeMode = Intake.Mode.OFF;
        boolean endgameWarned = false;
        boolean fullTelemetry = false;
        AimAndShoot.Status lastLedStatus = null;
        Gamepad pad = gamepad1;
        robot.flower.setTarget(FlowerMechanism.Position.UP);   // arriba todo el match

        while (opModeIsActive()) {
            robot.readInputs();

            // ===== Botones =====
            if (pad.bWasPressed()) robot.flower.toggle();
            if (pad.yWasPressed()) shooterAuto = !shooterAuto;
            if (pad.xWasPressed()) robot.aim.setAutoAim(!robot.aim.autoAim());
            if (pad.backWasPressed()) robot.aim.toggleSafeShot();   // Share: tiro seguro
            if (pad.touchpadWasPressed()) fullTelemetry = !fullTelemetry;

            // ===== Manejo =====
            double scale = 1.0;   // sin modo lento
            double forward = MathUtil.shapeStick(-pad.left_stick_y, DriveConstants.STICK_DEADBAND, DriveConstants.STICK_EXPONENT) * scale;
            double left = MathUtil.shapeStick(-pad.left_stick_x, DriveConstants.STICK_DEADBAND, DriveConstants.STICK_EXPONENT) * scale;
            double turn = MathUtil.shapeStick(-pad.right_stick_x, DriveConstants.STICK_DEADBAND, DriveConstants.STICK_EXPONENT)
                    * DriveConstants.TURN_SCALE * scale;
            boolean canFieldCentric = fieldCentric && robot.localization.isAvailable();
            if (canFieldCentric) {
                robot.drivetrain.driveFieldCentric(forward, left, turn,
                        MathUtil.wrapPi(robot.localization.pose().heading() - driverForward));
            } else {
                robot.drivetrain.driveRobotCentric(forward, left, turn);
            }

            // ===== Intake: R1 comer / apagar, L1 escupir / apagar (un toque) =====
            if (pad.rightBumperWasPressed()) intakeMode = intakeMode == Intake.Mode.IN ? Intake.Mode.OFF : Intake.Mode.IN;
            if (pad.leftBumperWasPressed()) intakeMode = intakeMode == Intake.Mode.OUT ? Intake.Mode.OFF : Intake.Mode.OUT;
            robot.intake.set(intakeMode);

            // ===== Torreta, shooter y tope =====
            boolean fire = pad.right_trigger > 0.5;
            // El shooter se prepara solo con un tiro calculado o en tiro seguro (listo al apretar R2)
            boolean spinUp = shooterAuto && (robot.solution().valid || robot.aim.isSafeShot());
            robot.updateAim(0, spinUp, fire && shooterAuto);
            // Disparando (tope abierto): los intakes empujan a potencia de disparo (80 % / 90 %)
            if (robot.aim.isFeeding() && intakeMode != Intake.Mode.OUT) robot.intake.set(Intake.Mode.FEED);

            robot.writeOutputs();

            // ===== Avisos =====
            if (matchTimer.seconds() >= MechanismConstants.ENDGAME_START_S && !endgameWarned) {
                endgameWarned = true;
                pad.rumbleBlips(3);
            }
            AimAndShoot.Status status = shooterAuto ? robot.aim.status() : AimAndShoot.Status.IDLE;
            if (status != lastLedStatus) {
                setLed(pad, status);
                lastLedStatus = status;
            }

            // ===== Pantalla =====
            telemetry.addData("Partido", "%s  |  %s  |  %.0f s", alliance.label,
                    canFieldCentric ? "field-centric" : "robot-centric", matchTimer.seconds());
            telemetry.addData("Modos", "shooter %s  |  apuntado %s  |  intake %s  |  flower %s",
                    shooterAuto ? "AUTO" : "APAGADO", robot.aim.autoAim() ? "AUTO" : "MANUAL",
                    intakeMode == Intake.Mode.OUT ? "ESCUPE" : intakeMode == Intake.Mode.IN ? "COME" : "off", robot.flower.target() == FlowerMechanism.Position.UP ? "arriba" : "ABAJO");
            if (robot.aim.isSafeShot()) {
                telemetry.addLine(String.format(java.util.Locale.US,
                        "TIRO SEGURO: torreta a %.0f°, %.0f in, sin tracking (Share regresa al automático)",
                        org.firstinspires.ftc.teamcode.config.TurretConstants.SAFE_TURRET_DEG,
                        org.firstinspires.ftc.teamcode.config.ShooterConstants.SAFE_DISTANCE_IN));
            }
            if (fullTelemetry) {
                robot.addTelemetry(telemetry);
            } else {
                robot.addCompactTelemetry(telemetry);
            }
            telemetry.update();
        }
        robot.stop();
    }

    private static void setLed(Gamepad gamepad, AimAndShoot.Status status) {
        switch (status) {
            case READY:
            case AIMED:
            case FIRING:
                gamepad.setLedColor(0, 1, 0, Gamepad.LED_DURATION_CONTINUOUS);
                break;
            case AIMING:
            case SEARCHING:
            case SPINNING_UP:
            case TRACKING_ANGLE:
                gamepad.setLedColor(1, 0.8, 0, Gamepad.LED_DURATION_CONTINUOUS);
                break;
            case NO_TARGET:
            case OUT_OF_RANGE:
                gamepad.setLedColor(1, 0, 0, Gamepad.LED_DURATION_CONTINUOUS);
                break;
            default:
                gamepad.setLedColor(0, 0, 1, Gamepad.LED_DURATION_CONTINUOUS);
        }
    }
}
