package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.commands.AimAndShoot;
import org.firstinspires.ftc.teamcode.config.AutoConstants;
import org.firstinspires.ftc.teamcode.config.AutoPlanConstants;
import org.firstinspires.ftc.teamcode.config.DriveConstants;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.FlowerMechanism;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.MathUtil;
import org.firstinspires.ftc.teamcode.util.PoseStorage;

/**
 * Autónomos de competencia (2026-11-27). Los traslados usan PEDRO PATHING (líneas rectas hacia
 * posiciones medidas desde el inicio, AutoPlanConstants) cuando Pedro está tuneado
 * (Constants.FORESIGHT_TUNED); si no, se trasladan con el Pinpoint como respaldo.
 *
 * FUERTE (empieza viendo el tag): salir y disparar las precargadas → ir por pelotas con el intake
 *   → regresar a disparar → estacionarse.
 * DÉBIL (empieza sin ver el tag): avanzar para salir de la zona → esperar con la torreta en HOME
 *   (sin moverla) a ver tags → si ve, apunta y dispara y luego intenta estacionarse; si no ve, nada.
 *
 * Inicio: flower lejos del piloto, torreta en home, robot quieto. Al terminar guarda la posición y
 * el ángulo de la torreta para el TeleOp.
 */
public abstract class FurbyAuto extends LinearOpMode {

    protected abstract Alliance alliance();

    /** true = FUERTE, false = DÉBIL. */
    protected abstract boolean strong();

    private Robot robot;
    /** Pedro (null si no está tuneado: entonces los traslados usan el Pinpoint directo). */
    private Follower follower;
    private Localizer pedroLocalizer;
    /** true mientras Pedro sigue una trayectoria (él maneja los motores del chasis). */
    private boolean following;
    private final ElapsedTime matchTimer = new ElapsedTime();
    private String stepLabel = "";
    /** Punto de control {x, y} para que el siguiente traslado sea curva (null = recta). */
    private double[] curveControl = null;
    /** Por qué no salió un disparo (se queda en pantalla hasta el final). */
    private String shotNote = "";

    @Override
    public void runOpMode() {
        telemetry = new JoinedTelemetry(telemetry, PanelsTelemetry.INSTANCE.getFtcTelemetry());
        Alliance alliance = alliance();
        boolean red = alliance == Alliance.RED;
        Localizer localizer = null;
        if (Constants.FORESIGHT_TUNED) {
            localizer = Constants.createLocalizer(hardwareMap);
            follower = Constants.createFollower(hardwareMap, localizer);
            pedroLocalizer = localizer;
        }
        // El chasis del robot siempre existe; mientras Pedro sigue una trayectoria se desactiva
        robot = new Robot(hardwareMap, alliance, localizer, true, DriveConstants.START_TURRET_DEG);
        robot.localization.setPose(Pose.zero());
        robot.turret.setAllowFullTurn(false);   // en el auto la torreta no da la vuelta larga: ayuda el chasis
        robot.aim.setAllowOutOfRange(true);     // los puntos de tiro del auto son fijos y probados
        double driverForward = -Math.toRadians(DriveConstants.startRotationDeg(alliance));

        while (opModeInInit()) {
            tick();
            robot.diagnostics.update(robot, 0);
            telemetry.addData("Autónomo", "%s  %s", strong() ? "FUERTE" : "DÉBIL", alliance.label);
            telemetry.addLine(strong() ? "Empieza VIENDO el tag. Flower lejos del piloto, torreta en home."
                    : "Empieza SIN ver el tag. Flower lejos del piloto, torreta en home.");
            telemetry.addData("Pinpoint", robot.localization.isAvailable() ? "listo" : "NO LISTO (se mueve por tiempo)");
            telemetry.addData("Traslados", follower != null ? "PEDRO" : "Pinpoint directo (Pedro sin tunear)");
            telemetry.addData("Ve tag", robot.observation() != null ? "sí" : "no");
            robot.turret.addInitTelemetry(telemetry);
            telemetry.update();
        }
        if (isStopRequested()) {
            robot.stop();
            return;
        }
        matchTimer.reset();
        robot.flower.setTarget(FlowerMechanism.Position.UP);

        if (strong()) {
            runStrong(red);
        } else {
            runWeak(red);
        }

        // Quieto hasta el final, sin disparar
        stepLabel = "terminado";
        while (opModeIsActive() && timeLeft()) {
            tick();
            robot.drivetrain.driveRobotCentric(0, 0, 0);
            robot.intake.set(Intake.Mode.OFF);
            robot.updateAim(0, false, false);
            robot.writeOutputs();
            show();
        }
        PoseStorage.save(robot.localization.pose(), robot.turret.angleDeg(), alliance, driverForward);
        if (follower != null) follower.stop();
        robot.stop();
    }

    // ===================== Planes =====================

    private void runStrong(boolean red) {
        double[] shoot = red ? AutoPlanConstants.RED_STRONG_SHOOT : AutoPlanConstants.BLUE_STRONG_SHOOT;
        double[] pickup = red ? AutoPlanConstants.RED_STRONG_PICKUP : AutoPlanConstants.BLUE_STRONG_PICKUP;
        double[] pickupEnd = red ? AutoPlanConstants.RED_STRONG_PICKUP_END : AutoPlanConstants.BLUE_STRONG_PICKUP_END;
        double[] shoot2 = red ? AutoPlanConstants.RED_STRONG_SHOOT2 : AutoPlanConstants.BLUE_STRONG_SHOOT2;
        double[] park = red ? AutoPlanConstants.RED_STRONG_PARK : AutoPlanConstants.BLUE_STRONG_PARK;
        double[] flowerVia = red ? AutoPlanConstants.RED_STRONG_FLOWER_VIA : AutoPlanConstants.BLUE_STRONG_FLOWER_VIA;
        double[] parkVia = red ? AutoPlanConstants.RED_STRONG_PARK_VIA : AutoPlanConstants.BLUE_STRONG_PARK_VIA;

        // 1) Salir y disparar las precargadas (si no hay posición de tiro, solo sale avanzando)
        if (isSet(shoot)) driveTo("ir a tirar", shoot, Intake.Mode.OFF, true);
        else leaveZone();
        shoot("disparar precargadas", AutoConstants.SHOOT_TIMEOUT_S);

        // 2) Frente a la flower: prende el intake y baja la flower
        if (isSet(pickup)) {
            // Primero a la izquierda (sin girar), luego gira 180° en el lugar, luego avanza
            if (isSet(flowerVia)) driveTo("a la izquierda", flowerVia, Intake.Mode.OFF, false);
            if (AutoPlanConstants.TURN_BEFORE_FLOWER) turnInPlace("girar hacia la flower", pickup[2]);
            double[] curve = red ? AutoPlanConstants.RED_STRONG_FLOWER_CURVE : AutoPlanConstants.BLUE_STRONG_FLOWER_CURVE;
            if (curve != null && curve.length >= 2 && (curve[0] != 0 || curve[1] != 0)) curveControl = curve;
            driveTo("frente a la flower (curva)", pickup, Intake.Mode.IN, false);
            curveControl = null;
        }
        if (isSet(pickup) || isSet(pickupEnd)) robot.flower.setTarget(FlowerMechanism.Position.DOWN);
        // 3) Entra a la flower y se queda comiendo
        if (isSet(pickupEnd)) {
            driveTo("recoger", pickupEnd, Intake.Mode.IN, false);
            hold("comiendo", AutoPlanConstants.PICKUP_EAT_S, Intake.Mode.IN);
        }
        if (AutoPlanConstants.FLOWER_UP_AFTER_EAT) robot.flower.setTarget(FlowerMechanism.Position.UP);

        // 4) Ir a disparar (SHOOT2; si no está, regresa a SHOOT)
        if (isSet(pickup) || isSet(pickupEnd)) {
            double[] target = isSet(shoot2) ? shoot2 : shoot;
            if (isSet(target)) driveTo("ir a tirar", target, Intake.Mode.IN, true);
            shoot("disparar", AutoConstants.SHOOT_TIMEOUT_S);
        }

        // 4) Estacionarse
        if (isSet(park)) {
            // Primero a la izquierda (sin girar) para no chocar, luego al estacionamiento
            if (isSet(parkVia)) driveTo("a la izquierda (estacionar)", parkVia, Intake.Mode.OFF, false);
            driveTo("estacionarse", park, Intake.Mode.OFF, false);
        }
    }

    private void runWeak(boolean red) {
        double[] park = red ? AutoPlanConstants.RED_WEAK_PARK : AutoPlanConstants.BLUE_WEAK_PARK;

        // 1) Avanzar para salir de la zona
        leaveZone();

        // 2) Esperar a ver tags SIN mover la torreta (en home)
        robot.aim.setAutoAim(false);
        boolean sawTag = false;
        stepLabel = "esperando ver tags (torreta en home)";
        while (opModeIsActive() && timeLeft()) {
            tick();
            robot.drivetrain.driveRobotCentric(0, 0, 0);
            robot.intake.set(Intake.Mode.OFF);
            if (robot.observation() != null) {
                sawTag = true;
                break;
            }
            robot.updateAim(0, true, false);   // el shooter se va preparando
            robot.writeOutputs();
            show();
        }
        robot.aim.setAutoAim(true);
        if (!sawTag) return;   // nunca vio tags: no hace nada más

        // 3) Vio tags: apunta, dispara y trata de estacionarse
        shoot("disparar", AutoConstants.SHOOT_TIMEOUT_S);
        if (isSet(park)) driveTo("estacionarse", park, Intake.Mode.OFF, false);
    }

    // ===================== Pasos =====================

    /** Gira en el lugar hasta el heading (grados), con el Pinpoint. La torreta sigue apuntando. */
    private void turnInPlace(String label, double headingDeg) {
        stepLabel = label;
        if (!robot.localization.isAvailable()) return;
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && timeLeft() && t.seconds() < AutoPlanConstants.TURN_TIMEOUT_S) {
            tick();
            double err = Math.toDegrees(MathUtil.wrapPi(Math.toRadians(headingDeg) - robot.localization.pose().heading()));
            if (Math.abs(err) < AutoPlanConstants.HEADING_TOL_DEG) break;
            double turn = MathUtil.clamp(AutoPlanConstants.TURN_KP * err,
                    -AutoPlanConstants.TURN_MAX, AutoPlanConstants.TURN_MAX);
            if (Math.abs(turn) < AutoPlanConstants.DRIVE_MIN) turn = Math.copySign(AutoPlanConstants.DRIVE_MIN, turn);
            robot.drivetrain.driveRobotCentric(0, 0, turn);
            robot.updateAim(0, false, false);
            robot.writeOutputs();
            show();
        }
        robot.drivetrain.driveRobotCentric(0, 0, 0);
    }

    /** Se queda quieto este tiempo con el intake así (la torreta sigue apuntando). */
    private void hold(String label, double seconds, Intake.Mode intake) {
        stepLabel = label;
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && timeLeft() && t.seconds() < seconds) {
            tick();
            robot.drivetrain.driveRobotCentric(0, 0, 0);
            robot.intake.set(intake);
            robot.updateAim(0, false, false);
            robot.writeOutputs();
            show();
        }
    }

    /** Avanza para salir de la zona: con el Pinpoint, WEAK_LEAVE_IN hacia adelante; sin él, por tiempo. */
    private void leaveZone() {
        if (robot.localization.isAvailable()) {
            Pose p = robot.localization.pose();
            double h = p.heading();
            double[] target = {p.x() + AutoPlanConstants.WEAK_LEAVE_IN * Math.cos(h),
                    p.y() + AutoPlanConstants.WEAK_LEAVE_IN * Math.sin(h), Math.toDegrees(h)};
            driveTo("salir de la zona", target, Intake.Mode.OFF, true);
            return;
        }
        stepLabel = "salir de la zona (por tiempo, sin Pinpoint)";
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && timeLeft() && t.seconds() < AutoPlanConstants.TIMED_LEAVE_S) {
            tick();
            robot.drivetrain.driveRobotCentric(AutoPlanConstants.TIMED_LEAVE_POWER, 0, 0);
            robot.updateAim(0, true, false);
            robot.writeOutputs();
            show();
        }
        robot.drivetrain.driveRobotCentric(0, 0, 0);
    }

    /** Un ciclo de sensores: Pedro (si está) actualiza el localizador, luego el robot lee todo. */
    private void tick() {
        if (following && follower != null) follower.update();       // Pedro maneja y actualiza la posición
        else if (pedroLocalizer != null) pedroLocalizer.update();   // solo la posición
        robot.readInputs();
    }

    /**
     * Se traslada a {x, y, heading} (pulgadas/grados desde el inicio): con PEDRO si está tuneado; si
     * no, con el Pinpoint directo. Sin Pinpoint no se mueve (sería a ciegas). La torreta apunta sola.
     */
    private void driveTo(String label, double[] target, Intake.Mode intake, boolean spinUp) {
        stepLabel = label;
        if (!robot.localization.isAvailable()) return;
        if (follower != null) {
            followWithPedro(target, intake, spinUp);
            return;
        }
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && timeLeft() && t.seconds() < AutoPlanConstants.DRIVE_TIMEOUT_S) {
            tick();
            if (!robot.localization.isAvailable()) break;
            Pose p = robot.localization.pose();
            double dx = target[0] - p.x(), dy = target[1] - p.y();
            double dist = Math.hypot(dx, dy);
            double headingErr = Math.toDegrees(MathUtil.wrapPi(Math.toRadians(target[2]) - p.heading()));
            if (dist < AutoPlanConstants.POS_TOL_IN && Math.abs(headingErr) < AutoPlanConstants.HEADING_TOL_DEG) break;

            // Error del campo (inicio) al marco del robot
            double h = p.heading();
            double fwd = dx * Math.cos(h) + dy * Math.sin(h);
            double left = -dx * Math.sin(h) + dy * Math.cos(h);
            double power = Math.min(AutoPlanConstants.DRIVE_MAX, AutoPlanConstants.DRIVE_KP * dist);
            if (dist >= AutoPlanConstants.POS_TOL_IN) power = Math.max(power, AutoPlanConstants.DRIVE_MIN);
            else power = 0;
            double scale = dist > 1e-6 ? power / dist : 0;
            double turn = MathUtil.clamp(AutoPlanConstants.TURN_KP * headingErr,
                    -AutoPlanConstants.TURN_MAX, AutoPlanConstants.TURN_MAX);
            robot.drivetrain.driveRobotCentric(fwd * scale, left * scale, turn);
            robot.intake.set(intake);
            robot.updateAim(0, spinUp, false);
            robot.writeOutputs();
            show();
        }
        robot.drivetrain.driveRobotCentric(0, 0, 0);
    }

    /** Línea recta de Pedro desde donde está hasta el objetivo, girando hasta su heading. */
    private void followWithPedro(double[] target, Intake.Mode intake, boolean spinUp) {
        Pose from = robot.localization.pose();
        // Gira por el lado corto: de -178.6° a 178.6° son 2.8°, no casi una vuelta
        double turn = Math.toRadians(target[2]) - from.heading();
        turn = Math.atan2(Math.sin(turn), Math.cos(turn));
        Pose to = new Pose(target[0], target[1], from.heading() + turn);
        robot.drivetrain.driveRobotCentric(0, 0, 0);
        robot.drivetrain.setEnabled(false);   // los motores del chasis los maneja Pedro
        following = true;
        if (curveControl != null) {
            Pose control = new Pose(curveControl[0], curveControl[1], from.heading());
            follower.follow(Paths.curve(from, control, to).linear(from, to));
        } else {
            follower.follow(Paths.line(from, to).linear(from, to));
        }
        ElapsedTime t = new ElapsedTime();
        try {
            while (opModeIsActive() && timeLeft() && follower.isBusy() && t.seconds() < AutoConstants.PATH_TIMEOUT_S) {
                tick();
                robot.intake.set(intake);
                robot.updateAim(0, spinUp, false);
                robot.writeOutputs();
                show();
            }
        } finally {
            following = false;
            follower.stop();
            robot.drivetrain.setEnabled(true);
            robot.drivetrain.driveRobotCentric(0, 0, 0);
        }
    }

    /**
     * Dispara: solo con un tiro calculado (si no, se perderían las pelotas). Termina SHOOT_TIME_S
     * después de abrir el tope, o al pasar el tiempo límite sin poder disparar.
     */
    private void shoot(String label, double timeoutS) {
        stepLabel = label;
        ElapsedTime t = new ElapsedTime();
        ElapsedTime firing = new ElapsedTime();
        boolean started = false;
        // Log 04:00: lo que le faltaba a la torreta quedaba justo en el límite (~2°) y "disparar" se
        // prendía y apagaba: el shooter subía y bajaba y nunca estuvo listo. Una vez que se puede
        // disparar, se queda disparando.
        boolean armed = false;
        while (opModeIsActive() && timeLeft()) {
            tick();
            // Lo que la torreta no alcanza por su límite lo gira el chasis (sin moverse de lugar)
            double shortfall = robot.turret.shortfallDeg();
            double chassisTurn = 0;
            if (robot.aim.isUsingSolution() && Math.abs(shortfall) > AutoPlanConstants.SHORTFALL_TOL_DEG) {
                chassisTurn = MathUtil.clamp(AutoPlanConstants.TURN_KP * shortfall,
                        -AutoPlanConstants.TURN_MAX, AutoPlanConstants.TURN_MAX);
                if (Math.abs(chassisTurn) < AutoPlanConstants.ASSIST_MIN_TURN) {
                    chassisTurn = Math.copySign(AutoPlanConstants.ASSIST_MIN_TURN, chassisTurn);
                }
            }
            robot.drivetrain.driveRobotCentric(0, 0, chassisTurn);
            if (Math.abs(shortfall) <= AutoPlanConstants.SHORTFALL_TOL_DEG) armed = true;
            boolean fire = robot.aim.isUsingSolution() && (started || armed);
            robot.updateAim(0, true, fire);
            robot.intake.set(robot.aim.isFeeding() ? Intake.Mode.FEED : Intake.Mode.OFF);
            robot.writeOutputs();
            if (!started && robot.aim.status() == AimAndShoot.Status.FIRING) {
                started = true;
                firing.reset();
            }
            show();
            if (started && firing.seconds() > AutoConstants.SHOOT_TIME_S) break;
            if (!started && t.seconds() > timeoutS) {
                String why = robot.aim.status().label;
                if (robot.aim.isUsingSolution()) why += String.format(" (%.0f in)", robot.solution().distanceIn);
                if (!robot.shooter.isReady()) why += ", shooter no listo";
                if (Math.abs(robot.turret.shortfallDeg()) > AutoPlanConstants.SHORTFALL_TOL_DEG) {
                    why += String.format(", a la torreta le faltan %.0f°", robot.turret.shortfallDeg());
                }
                shotNote += label + ": NO disparó → " + why + "\n";
                break;
            }
        }
    }

    // ===================== Utilidades =====================

    private static boolean isSet(double[] pose) {
        return pose != null && pose.length >= 3 && (pose[0] != 0 || pose[1] != 0 || pose[2] != 0);
    }

    private boolean timeLeft() {
        return matchTimer.seconds() < AutoConstants.AUTO_END_S;
    }

    private void show() {
        Pose p = robot.localization.pose();
        telemetry.addData("Autónomo", "%s  |  %.1f s", strong() ? "FUERTE" : "DÉBIL", matchTimer.seconds());
        telemetry.addData("Paso", stepLabel);
        if (!shotNote.isEmpty()) telemetry.addLine(shotNote.trim());
        telemetry.addData("Posición", "x %.1f  y %.1f in  heading %.0f°", p.x(), p.y(), Math.toDegrees(p.heading()));
        robot.addCompactTelemetry(telemetry);
        telemetry.update();
    }
}
