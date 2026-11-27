package org.firstinspires.ftc.teamcode.opmodes.test;

import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.commands.FeedLatch;
import org.firstinspires.ftc.teamcode.commands.ShotSolver;
import org.firstinspires.ftc.teamcode.config.DriveConstants;
import org.firstinspires.ftc.teamcode.config.ShooterConstants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.MathUtil;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import java.util.Locale;

/*
 * Llena la tabla de tiro: desde varias distancias, busca las RPM que meten la pelota en la CELL y
 * guárdalas. Al final la pantalla muestra la tabla lista para copiar a ShooterConstants.
 *
 * Simplificado 2026-11-24: el shooter arranca prendido, el intake mete solo mientras disparas, la
 * torreta apunta sola, y la pantalla dice qué hacer en cada momento.
 *
 * Control (REV: ✕ = A, ○ = B, □ = X, △ = Y):
 *   INIT: ○ = alianza roja, ✕ = alianza azul.
 *   R2 (mantener)      DISPARAR (el intake mete solo; el tope abre con las RPM listas)
 *   D-pad ↑ / ↓        motor IZQUIERDO +50 / -50
 *   △ / ✕              motor DERECHO +50 / -50
 *   R1 / L1            los DOS motores +50 / -50
 *   □                  GUARDAR este punto (distancia + RPM), también en /sdcard/FIRST/tiro.csv
 *   Share              borrar el último punto guardado
 *   Options            empezar con las RPM que dice la tabla para esta distancia
 *   ○                  intake prendido / apagado (para cargar pelotas sin disparar)
 *   D-pad ←            shooter prendido / apagado
 *   Sticks             mover el robot despacio
 */
@TeleOp(name = "Test 6: Tiro", group = "Test")
public class ShooterTestOpMode extends LinearOpMode {

    /** Log del Driver Hub (la telemetría combinada con Panels no tiene log()). */
    org.firstinspires.ftc.robotcore.external.Telemetry.Log dsLog;

    /** Cada punto guardado (□) también se escribe aquí, para no perderlo al detener el OpMode. */
    static final java.io.File SAVE_FILE = new java.io.File(
            org.firstinspires.ftc.robotcore.internal.system.AppUtil.FIRST_FOLDER, "tiro.csv");

    static final double RPM_STEP = 50;
    static final double RPM_BIG_STEP = 250;
    static final double SPLIT_STEP = 25;
    static final double DRIVE_SCALE = 0.35;

    /** Un punto de la tabla. */
    static final class Point {
        final double distanceIn, rpmLeft, rpmRight;
        Point(double distanceIn, double rpmLeft, double rpmRight) {
            this.distanceIn = distanceIn;
            this.rpmLeft = rpmLeft;
            this.rpmRight = rpmRight;
        }
    }

    /** Agrega una línea a tiro.csv: fecha, acción, distancia (in), RPM izquierda, RPM derecha. */
    void writeCsv(String action, Point p) {
        String line = String.format(Locale.US, "%s,%s,%.0f,%.0f,%.0f%n",
                new java.text.SimpleDateFormat("yyyy-MM-dd HH:mm:ss", Locale.US).format(new java.util.Date()),
                action, p.distanceIn, p.rpmLeft, p.rpmRight);
        boolean isNew = !SAVE_FILE.exists();
        try (java.io.FileWriter writer = new java.io.FileWriter(SAVE_FILE, true)) {
            if (isNew) writer.write("fecha,accion,distancia_in,rpm_izq,rpm_der\n");
            writer.write(line);
        } catch (java.io.IOException e) {
            dsLog.add("No se pudo guardar en tiro.csv: %s", e.getMessage());
        }
        com.qualcomm.robotcore.util.RobotLog.ii("Test6Tiro", line.trim());
    }

    @Override
    public void runOpMode() {
        dsLog = telemetry.log();   // la telemetría combinada con Panels no tiene log()
        telemetry = new JoinedTelemetry(telemetry, PanelsTelemetry.INSTANCE.getFtcTelemetry());
        Alliance alliance = Alliance.RED;
        Robot robot = new Robot(hardwareMap, alliance, null, true, DriveConstants.START_TURRET_DEG);
        robot.localization.setPose(Pose.zero());

        while (opModeInInit()) {
            if (gamepad1.bWasPressed()) alliance = Alliance.RED;
            if (gamepad1.aWasPressed()) alliance = Alliance.BLUE;
            robot.tracker.setAlliance(alliance);
            robot.readInputs();
            robot.diagnostics.update(robot, 0);
            telemetry.addLine("TEST 6: TIRO");
            telemetry.addData("Alianza", "%s  (○ roja, ✕ azul)", alliance.label);
            telemetry.addLine("Torreta en home. Presiona PLAY: el shooter arranca solo.");
            robot.turret.addInitTelemetry(telemetry);
            telemetry.update();
        }
        if (isStopRequested()) {
            robot.stop();
            return;
        }

        boolean shooterOn = true;
        boolean intakeOn = false;
        FeedLatch feedLatch = new FeedLatch();
        double rpmLeft = ShooterConstants.PREPARE_RPM;
        double rpmRight = ShooterConstants.PREPARE_RPM;
        List<Point> points = new ArrayList<>();

        while (opModeIsActive()) {
            robot.readInputs();
            ShotSolver.Solution solution = robot.solution();
            boolean fire = gamepad1.right_trigger > 0.5;

            // ---------- Botones ----------
            if (gamepad1.dpadLeftWasPressed()) shooterOn = !shooterOn;
            if (gamepad1.bWasPressed()) intakeOn = !intakeOn;
            // Motor izquierdo: D-pad ↑ / ↓ · Motor derecho: △ / ✕ · Los dos: R1 / L1
            if (gamepad1.dpadUpWasPressed()) rpmLeft += RPM_STEP;
            if (gamepad1.dpadDownWasPressed()) rpmLeft -= RPM_STEP;
            if (gamepad1.yWasPressed()) rpmRight += RPM_STEP;
            if (gamepad1.aWasPressed()) rpmRight -= RPM_STEP;
            if (gamepad1.rightBumperWasPressed()) { rpmLeft += RPM_STEP; rpmRight += RPM_STEP; }
            if (gamepad1.leftBumperWasPressed()) { rpmLeft -= RPM_STEP; rpmRight -= RPM_STEP; }
            if (gamepad1.startWasPressed() && solution.valid) {
                double[] table = ShotSolver.rpmFor(solution.distanceIn);
                rpmLeft = table[0];
                rpmRight = table[1];
            }
            rpmLeft = MathUtil.clamp(rpmLeft, 0, ShooterConstants.MAX_RPM);
            rpmRight = MathUtil.clamp(rpmRight, 0, ShooterConstants.MAX_RPM);
            if (gamepad1.xWasPressed()) {
                if (solution.valid) {
                    Point p = new Point(Math.round(solution.distanceIn), rpmLeft, rpmRight);
                    points.add(p);
                    writeCsv("guardado", p);
                    dsLog.add("Guardado: %.0f in -> %.0f / %.0f RPM", p.distanceIn, p.rpmLeft, p.rpmRight);
                } else {
                    dsLog.add("No se guardó: la cámara no ve la CELL (sin distancia).");
                }
            }
            if (gamepad1.backWasPressed() && !points.isEmpty()) {
                Point p = points.remove(points.size() - 1);
                writeCsv("borrado", p);
                dsLog.add("Borrado: %.0f in", p.distanceIn);
            }

            // ---------- Robot ----------
            double forward = MathUtil.shapeStick(-gamepad1.left_stick_y, DriveConstants.STICK_DEADBAND, 1) * DRIVE_SCALE;
            double left = MathUtil.shapeStick(-gamepad1.left_stick_x, DriveConstants.STICK_DEADBAND, 1) * DRIVE_SCALE;
            double turn = MathUtil.shapeStick(-gamepad1.right_stick_x, DriveConstants.STICK_DEADBAND, 1) * DRIVE_SCALE;
            robot.drivetrain.driveRobotCentric(forward, left, turn);

            robot.updateAim(0, false, false);   // la torreta apunta sola; el shooter lo controla esta prueba
            if (shooterOn) robot.shooter.setTargets(rpmLeft, rpmRight); else robot.shooter.off();
            // Misma regla que el TeleOp: abre con las RPM listas y no cierra hasta terminar la ráfaga
            boolean open = feedLatch.update(fire && shooterOn, robot.shooter.isReady());
            robot.indexer.setOpen(open);
            // Igual que el TeleOp: con el tope abierto los intakes empujan a potencia de disparo
            if (open) robot.intake.set(Intake.Mode.FEED);
            else robot.intake.set(intakeOn || fire ? Intake.Mode.IN : Intake.Mode.OFF);

            robot.writeOutputs();

            // ---------- Pantalla ----------
            boolean ready = robot.shooter.isReady();
            telemetry.addLine("TEST 6: TIRO");
            telemetry.addData("Distancia", solution.valid ? String.format(Locale.US, "%.0f in", solution.distanceIn)
                    : "--- (no ve la CELL)");
            telemetry.addData("Izquierdo (↑ ↓)", "%.0f RPM", rpmLeft);
            telemetry.addData("Derecho (△ ✕)", "%.0f RPM", rpmRight);
            telemetry.addData("Shooter", "%s",
                    !shooterOn ? "APAGADO (D-pad ←)" : ready ? "LISTO" : String.format(Locale.US, "subiendo (%.0f / %.0f)",
                            robot.shooter.rpmLeft(), robot.shooter.rpmRight()));
            if (solution.valid) {
                double[] table = ShotSolver.rpmFor(solution.distanceIn);
                telemetry.addData("La tabla actual dice", "%.0f / %.0f  (Options para usarla)", table[0], table[1]);
            }
            double view = robot.cellViewDeg();
            telemetry.addData("Vista de la CELL", Double.isNaN(view) ? "---"
                    : String.format(Locale.US, "%+.0f°  (0 = de frente, + = robot a la DERECHA)  |  dentro %.0f in",
                    view, org.firstinspires.ftc.teamcode.config.VisionConstants.AIM_DEPTH_IN));
            telemetry.addData("Ahora", nextStep(solution.valid, shooterOn, ready, robot.turret.isOnTarget(), open));
            telemetry.addLine("");
            telemetry.addLine("R2 disparar · IZQ ↑↓ · DER △✕ · los dos R1/L1 (±50)");
            telemetry.addLine("□ GUARDAR · Share borrar · Options usar tabla · ○ intake · D-pad ← shooter");
            telemetry.addLine("");
            addPoints(points);
            telemetry.update();
        }
        robot.stop();
    }

    /** Qué hacer ahora, en una línea. */
    static String nextStep(boolean hasDistance, boolean shooterOn, boolean ready, boolean aimed, boolean open) {
        if (!hasDistance) return "mueve el robot hasta que vea la CELL";
        if (!shooterOn) return "prende el shooter con D-pad ←";
        if (open) return "disparando...";
        if (!aimed) return "espera a que la torreta apunte";
        if (!ready) return "espera a que las RPM lleguen (LISTO)";
        return "R2 para disparar. Corta → ↑. Larga → ↓. Entran seguido → □";
    }

    /** Lista de puntos guardados y la tabla lista para copiar. */
    void addPoints(List<Point> points) {
        if (points.isEmpty()) {
            telemetry.addLine("Guardados: ninguno todavía. Empieza cerca y ve alejándote.");
            return;
        }
        List<Point> sorted = new ArrayList<>(points);
        sorted.sort(Comparator.comparingDouble(p -> p.distanceIn));
        StringBuilder list = new StringBuilder();
        StringBuilder dist = new StringBuilder(), left = new StringBuilder(), right = new StringBuilder();
        for (int i = 0; i < sorted.size(); i++) {
            Point p = sorted.get(i);
            String sep = i == 0 ? "" : ", ";
            list.append(i == 0 ? "" : "  |  ").append(String.format(Locale.US, "%.0f in: %.0f/%.0f", p.distanceIn, p.rpmLeft, p.rpmRight));
            dist.append(sep).append(String.format(Locale.US, "%.0f", p.distanceIn));
            left.append(sep).append(String.format(Locale.US, "%.0f", p.rpmLeft));
            right.append(sep).append(String.format(Locale.US, "%.0f", p.rpmRight));
        }
        telemetry.addData("Guardados (" + sorted.size() + ")", list.toString());
        telemetry.addLine("Para ShooterConstants (mándame foto):");
        telemetry.addLine("TABLE_DISTANCE_IN = {" + dist + "}");
        telemetry.addLine("TABLE_RPM_LEFT = {" + left + "}");
        telemetry.addLine("TABLE_RPM_RIGHT = {" + right + "}");
    }
}
