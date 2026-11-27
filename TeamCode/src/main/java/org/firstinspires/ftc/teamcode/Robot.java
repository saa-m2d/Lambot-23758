package org.firstinspires.ftc.teamcode;

import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.commands.AimAndShoot;
import org.firstinspires.ftc.teamcode.commands.ShotSolver;
import org.firstinspires.ftc.teamcode.commands.TargetTracker;
import org.firstinspires.ftc.teamcode.config.VisionConstants;
import org.firstinspires.ftc.teamcode.diagnostics.ErrorDetectionSystem;
import org.firstinspires.ftc.teamcode.subsystems.BatteryMonitor;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.FlowerMechanism;
import org.firstinspires.ftc.teamcode.subsystems.HardwareCheck;
import org.firstinspires.ftc.teamcode.subsystems.Indexer;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Localization;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.subsystems.Vision;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.MathUtil;
import org.firstinspires.ftc.teamcode.util.PoseHistory;

import java.util.List;

/**
 * Todo el robot. Cada ciclo del OpMode:
 *   1. {@link #readInputs()}: lee sensores, ve la CELL, calcula el tiro.
 *   2. el OpMode decide (sticks, botones o el plan del autónomo).
 *   3. {@link #writeOutputs()}: cada subsistema aplica lo decidido y se revisan fallas.
 */
public class Robot {
    public final HardwareCheck hardware;
    public final BatteryMonitor battery;
    /** null en el autónomo con PedroPathing (Pedro maneja el chasis). */
    public final Drivetrain drivetrain;
    public final Localization localization;
    public final Intake intake;
    public final Indexer indexer;
    public final Shooter shooter;
    public final Turret turret;
    public final Vision vision;
    public final FlowerMechanism flower;

    public final TargetTracker tracker;
    public final ShotSolver solver = new ShotSolver();
    public final AimAndShoot aim;
    public final ErrorDetectionSystem diagnostics = new ErrorDetectionSystem();

    private final List<LynxModule> hubs;
    private ShotSolver.Solution solution = ShotSolver.Solution.invalid();
    private Vision.CellObservation observation;
    /** Ángulo de torreta que pide la cámara en este ciclo (NaN si no ve la CELL objetivo). */
    private double cameraTurretDeg = Double.NaN;
    /** Adelanto del ángulo por disparar en movimiento (0 quieto o sin Pinpoint). */
    private double moveLeadDeg;
    /** La cámara ve la CELL objetivo en este ciclo. */
    private boolean tagSeen;
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime logTimer = new ElapsedTime();
    private double loopMs;

    /**
     * @param externalLocalizer el localizador del Follower de Pedro (autónomo), o null
     * @param useDrivetrain     false si Pedro maneja el chasis
     * @param turretHintDeg     ángulo esperado de la torreta al encender (desde el frente; 90 = en home)
     */
    public Robot(HardwareMap hardwareMap, Alliance alliance, Localizer externalLocalizer,
                 boolean useDrivetrain, double turretHintDeg) {
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        hardware = new HardwareCheck(hardwareMap);
        battery = new BatteryMonitor(hardwareMap);
        drivetrain = useDrivetrain ? new Drivetrain(hardware) : null;
        localization = new Localization(hardware, externalLocalizer, externalLocalizer == null);
        intake = new Intake(hardware);
        indexer = new Indexer(hardware);
        shooter = new Shooter(hardware, battery);
        turret = new Turret(hardware, turretHintDeg);
        vision = new Vision(hardware);
        flower = new FlowerMechanism(hardware);

        tracker = new TargetTracker(alliance);
        aim = new AimAndShoot(turret, shooter, indexer);
    }

    /** Lee sensores, actualiza el objetivo y calcula el tiro. */
    public void readInputs() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        battery.update();
        localization.update();
        shooter.readSensors();
        turret.readSensors();
        localization.record(turret.angleDeg());

        Pose pose = localization.pose();
        vision.update(Math.toDegrees(pose.heading()) + turret.angleDeg());
        observation = vision.observe(tracker.alliance());
        tracker.update(observation, localization, localization.omega(), turret.rateDegS());
        if (VisionConstants.USE_MEGATAG) applyMegaTag2();

        if (localization.isAvailable()) {
            // Con Pinpoint: la CELL vista se guarda en el campo en cada foto y se apunta a ella
            // (permite disparar en movimiento y seguir apuntando si se pierden los tags)
            solver.setTargetFace(tracker.targetFaceRad());
            solution = solver.solve(localization.pose(), localization.vx(), localization.vy(), localization.omega(),
                    tracker.target(), aim.shootOnMove(), aim.rpmTrim());
            // Cuánto se adelanta el ángulo por disparar en movimiento (se suma al de la cámara)
            moveLeadDeg = 0;
            if (solution.valid && aim.shootOnMove()) {
                ShotSolver.Solution still = solver.solve(localization.pose(), localization.vx(), localization.vy(),
                        localization.omega(), tracker.target(), false, aim.rpmTrim());
                if (still.valid) moveLeadDeg = MathUtil.wrap180(solution.turretDeg - still.turretDeg);
            }
        } else {
            // Sin Pinpoint: directo con lo que ve la cámara
            Vision.CellObservation seen = observation;
            if (seen != null && tracker.override() != null && seen.cell != tracker.override()) seen = null;
            PoseHistory.Sample atCapture = seen != null ? localization.at(seen.captureNanos) : null;
            double turretAtCapture = atCapture != null ? atCapture.turretDeg : turret.angleDeg();
            solution = solver.solveFromObservation(seen, turretAtCapture, aim.rpmTrim());
            moveLeadDeg = 0;
        }
        double fromCamera = cameraTurretDeg(pose);
        tagSeen = !Double.isNaN(fromCamera);
        if (tagSeen) fromCamera = MathUtil.wrap180(fromCamera + moveLeadDeg);
        // Apuntado fusionado: con Pinpoint funcionando y la CELL ya ubicada, la torreta apunta a la
        // memoria (que la cámara corrige en cada foto) y no directo a la cámara. Sin eso, cámara.
        boolean fused = VisionConstants.FUSED_AIM && localization.isAvailable() && solution.valid;
        cameraTurretDeg = fused ? Double.NaN : fromCamera;
    }

    /**
     * Hacia dónde debe ver la torreta según la foto de la cámara (manda sobre la memoria del
     * Pinpoint mientras se ve el tag). Ángulo de la torreta al tomar la foto + ángulo al tag en la
     * foto + lo que giró el chasis desde la foto. NaN si no se ve la CELL.
     */
    private double cameraTurretDeg(Pose pose) {
        Vision.CellObservation seen = observation;
        if (seen == null) return Double.NaN;
        if (tracker.override() != null && seen.cell != tracker.override()) return Double.NaN;
        PoseHistory.Sample atCapture = localization.at(seen.captureNanos);
        double turretAtCapture = atCapture != null ? atCapture.turretDeg : turret.angleDeg();
        double toTagDeg = seen.hasRange && Math.hypot(seen.forwardIn, seen.leftIn) > 1
                ? Math.toDegrees(Math.atan2(seen.leftIn, seen.forwardIn))
                : seen.bearingDeg;
        double chassisTurnDeg = 0;
        if (localization.isAvailable() && atCapture != null) {
            chassisTurnDeg = Math.toDegrees(MathUtil.wrapPi(atCapture.pose.heading() - pose.heading()));
        }
        return MathUtil.wrap180(turretAtCapture + toTagDeg + chassisTurnDeg);
    }

    /** Aplica las salidas de todos los subsistemas y revisa fallas. */
    public void writeOutputs() {
        if (drivetrain != null) {
            drivetrain.periodic();
            localization.setDriveCommand(drivetrain.commandMagnitude());
        }
        intake.updateCurrent();
        intake.periodic();
        shooter.periodic();
        turret.periodic();
        indexer.periodic();
        flower.periodic();
        loopMs = loopTimer.milliseconds();
        loopTimer.reset();
        diagnostics.update(this, loopMs);
        logState();
    }

    /**
     * Registro para diagnosticar después (robotControllerLog.txt, etiqueta "FurbyTurret"), 10 veces
     * por segundo: ángulo y objetivo de la torreta, potencia, voltajes de los encoders, estado del
     * apuntado, cámara, Pinpoint y duración del ciclo. Se baja con ADB aunque no haya internet.
     */
    private void logState() {
        if (logTimer.milliseconds() < 100) return;
        logTimer.reset();
        Pose pose = localization.pose();
        com.qualcomm.robotcore.util.RobotLog.ii("FurbyTurret", String.format(java.util.Locale.US,
                "ang %.1f tgt %.1f rate %.0f pwr %.2f mode %s onT %b vL %.3f vR %.3f diff %.1f enc %s/%d | aim %s seen %b cam %.1f sol %b %.1f dist %.0f | "
                        + "cell %s mem %s | ll %b %dms | pp %b frozen %b x %.1f y %.1f h %.1f | loop %.0fms"
                        + " | shooter %.0f/%.0f -> %.0f/%.0f pwr %.2f/%.2f ready %b | bat %.2fV",
                turret.angleDeg(), turret.targetDeg(), turret.rateDegS(), turret.appliedPower(), turret.mode(),
                turret.isOnTarget(), turret.leftVoltage(), turret.rightVoltage(), turret.encoderDifference(),
                turret.primaryName(), turret.encoderFailovers(),
                aim.status(), tagSeen, cameraTurretDeg, solution.valid, solution.turretDeg, solution.distanceIn,
                tracker.targetCell(), tracker.target() == null ? "-" : tracker.isFresh() ? "fresh" : "old",
                vision.isConnected(), vision.timeSinceLastUpdateMs(),
                localization.isAvailable(), localization.isFrozen(), pose.x(), pose.y(), Math.toDegrees(pose.heading()),
                loopMs,
                shooter.rpmLeft(), shooter.rpmRight(), shooter.targetLeft(), shooter.targetRight(),
                shooter.powerLeft(), shooter.powerRight(), shooter.isReady(), battery.voltage()));
    }

    /** Apunta, prepara y dispara según lo que pide el OpMode. */
    public void updateAim(double manualTurret, boolean spinUp, boolean fire) {
        double chassisRateDegS = localization.isAvailable() ? Math.toDegrees(localization.omega()) : 0;
        aim.update(solution, observation, cameraTurretDeg, tagSeen, chassisRateDegS, manualTurret, spinUp, fire);
    }

    public ShotSolver.Solution solution() {
        return solution;
    }

    public Vision.CellObservation observation() {
        return observation;
    }

    public double loopMs() {
        return loopMs;
    }

    /** Corrige un poco la posición con MegaTag 2 si la lectura es creíble. */
    private void applyMegaTag2() {
        Pose3D megaTag = vision.megaTag2();
        if (megaTag == null || vision.megaTagTagCount() < 1) return;
        PoseHistory.Sample sample = localization.at(vision.captureNanos());
        if (sample == null) return;
        Position axis = megaTag.getPosition().toUnit(DistanceUnit.INCH);
        double heading = sample.pose.heading();
        double robotX = axis.x - (VisionConstants.TURRET_AXIS_FORWARD_IN * Math.cos(heading)
                - VisionConstants.TURRET_AXIS_LEFT_IN * Math.sin(heading));
        double robotY = axis.y - (VisionConstants.TURRET_AXIS_FORWARD_IN * Math.sin(heading)
                + VisionConstants.TURRET_AXIS_LEFT_IN * Math.cos(heading));
        if (Math.abs(robotX) > VisionConstants.FIELD_HALF_IN || Math.abs(robotY) > VisionConstants.FIELD_HALF_IN) return;
        double dx = robotX - sample.pose.x();
        double dy = robotY - sample.pose.y();
        if (Math.hypot(dx, dy) > VisionConstants.MEGATAG_MAX_JUMP_IN) return;
        localization.nudge(dx * VisionConstants.MEGATAG_BLEND, dy * VisionConstants.MEGATAG_BLEND);
    }

    /**
     * Pone la posición del robot (incluido el heading) con MegaTag 1. Solo con el robot quieto
     * viendo tags. Borra los objetivos aprendidos (cambia el marco de coordenadas).
     *
     * @return true si había una lectura válida
     */
    public boolean relocalizeWithMegaTag1() {
        Pose3D megaTag = vision.megaTag1();
        if (megaTag == null || vision.megaTagTagCount() < 1) return false;
        Position axis = megaTag.getPosition().toUnit(DistanceUnit.INCH);
        double cameraYawDeg = megaTag.getOrientation().getYaw(AngleUnit.DEGREES);
        double heading = Math.toRadians(cameraYawDeg - turret.angleDeg());
        double robotX = axis.x - (VisionConstants.TURRET_AXIS_FORWARD_IN * Math.cos(heading)
                - VisionConstants.TURRET_AXIS_LEFT_IN * Math.sin(heading));
        double robotY = axis.y - (VisionConstants.TURRET_AXIS_FORWARD_IN * Math.sin(heading)
                + VisionConstants.TURRET_AXIS_LEFT_IN * Math.cos(heading));
        localization.setPose(new Pose(robotX, robotY, heading));
        tracker.clear();
        return true;
    }

    /** Todo sin potencia. */
    public void stop() {
        if (drivetrain != null) drivetrain.stop();
        intake.stop();
        shooter.stop();
        indexer.stop();
        turret.stop();
        flower.stop();
        vision.stop();
    }

    /**
     * Pantalla corta para el piloto: solo fallas CRÍTICAS (máximo 2) y el estado de cada cosa en
     * una línea. Los avisos menores se ven con el touchpad (pantalla completa).
     */
    public void addCompactTelemetry(Telemetry telemetry) {
        int shown = 0;
        for (ErrorDetectionSystem.Alert alert : diagnostics.alerts()) {
            if (alert.severity != ErrorDetectionSystem.Severity.CRITICAL || shown >= 2) continue;
            telemetry.addLine("!! " + alert.message);
            shown++;
        }
        telemetry.addData("Torreta", turretStatus());
        telemetry.addData("Tiro", aim.isUsingSolution()
                ? String.format("%s  (%.0f in)", aim.status().label, solution.distanceIn)
                : aim.status().label);
        telemetry.addData("Shooter", !shooter.isEnabled() ? "apagado"
                : String.format("%s  %.0f/%.0f  %.0f/%.0f", shooter.isReady() ? "LISTO" : "subiendo",
                shooter.rpmLeft(), shooter.targetLeft(), shooter.rpmRight(), shooter.targetRight()));
        telemetry.addData("Batería", "%.1f V", battery.voltage());
    }

    /** Qué está haciendo la torreta, en palabras. */
    private String turretStatus() {
        if (!turret.isAvailable()) return "FALTA HARDWARE";
        String target = tracker.target() == null ? (observation != null ? "viendo la CELL" : "sin objetivo")
                : tracker.isFresh() ? "siguiendo la CELL" : "apuntando con odometría (no ve la CELL)";
        if (turret.mode() == Turret.Mode.MANUAL) target = aim.isSearching() ? "buscando la CELL" : "manual";
        String warning = turret.isWrongDirection() ? "  (aviso: fue al revés)"
                : turret.isStalled() ? "  (aviso: le cuesta avanzar)" : "";
        return String.format("%s  %.0f°%s%s", target, turret.angleDeg(),
                turret.isOnTarget() ? "  EN OBJETIVO" : "", warning);
    }

    /**
     * Desde qué lado ve el robot a la CELL objetivo (grados): 0 = de frente, positivo = el robot
     * está a la DERECHA de la CELL (viéndola), negativo = a la izquierda. NaN si no se sabe.
     */
    public double cellViewDeg() {
        double face = tracker.targetFaceRad();
        com.pedropathing.math.Vector2D cell = tracker.target();
        if (Double.isNaN(face) || cell == null) return Double.NaN;
        com.pedropathing.math.Vector2D axis = TargetTracker.axisPosition(localization.pose());
        double vx = axis.x() - cell.x(), vy = axis.y() - cell.y();
        double nx = Math.cos(face), ny = Math.sin(face);
        return Math.toDegrees(Math.atan2(nx * vy - ny * vx, nx * vx + ny * vy));
    }

    public void addTelemetry(Telemetry telemetry) {
        diagnostics.addTelemetry(telemetry);
        aim.addTelemetry(telemetry, solution);
        telemetry.addData("Objetivo", "CELL %s%s  %s",
                tracker.targetCell() == null ? "ninguna" : tracker.targetCell().label,
                tracker.override() != null ? " (fijada a mano)" : "",
                tracker.target() == null ? "sin posición" : tracker.isFresh() ? "vista" : "solo odometría");
        localization.addTelemetry(telemetry);
        turret.addTelemetry(telemetry);
        shooter.addTelemetry(telemetry);
        indexer.addTelemetry(telemetry);
        intake.addTelemetry(telemetry);
        flower.addTelemetry(telemetry);
        vision.addTelemetry(telemetry);
        if (drivetrain != null) drivetrain.addTelemetry(telemetry);
        telemetry.addData("Batería / ciclo", "%.1f V  |  %.0f ms", battery.voltage(), loopMs);
    }
}
