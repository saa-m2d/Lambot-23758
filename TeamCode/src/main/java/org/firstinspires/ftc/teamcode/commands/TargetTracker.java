package org.firstinspires.ftc.teamcode.commands;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;

import org.firstinspires.ftc.teamcode.config.VisionConstants;
import org.firstinspires.ftc.teamcode.subsystems.Localization;
import org.firstinspires.ftc.teamcode.subsystems.Vision;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.MathUtil;
import org.firstinspires.ftc.teamcode.util.PoseHistory;

import java.util.EnumMap;
import java.util.Map;

/**
 * Recuerda dónde está cada CELL de la alianza, en las coordenadas del Pinpoint.
 *
 * Cada vez que la cámara ve una CELL, calcula su posición con la del robot y la torreta en el
 * momento de la foto, y la mezcla con lo que ya tenía. La CELL activa (a la que se apunta) es la
 * que se ve arriba; el operador puede fijarla a mano.
 */
public class TargetTracker {
    private static class CellState {
        boolean known;
        double x, y;
        long lastSeenNanos;
        /** Última vez que la cámara la vio (aunque la foto no se haya usado). */
        long lastObservedNanos;
        /** Cuántos tags de esta CELL se han visto a la vez (lo normal al verla completa). */
        int maxTags;
        long maxTagsSeenNanos;
        /** Hacia dónde mira la cara de la CELL, en el campo (radianes); válido si hasFace. */
        double faceRad;
        boolean hasFace;
        /** Fotos seguidas cuya DISTANCIA no coincide con lo guardado (y sí entre ellas). */
        int disagree;
        double candidateRange;
    }

    private Alliance alliance;
    private final Map<Alliance.Cell, CellState> cells = new EnumMap<>(Alliance.Cell.class);
    private Alliance.Cell active;
    private Alliance.Cell override;
    private Alliance.Cell pending;
    private long pendingSinceNanos;
    private Vision.CellObservation lastObservation;
    private boolean seenThisLoop;

    public TargetTracker(Alliance alliance) {
        this.alliance = alliance;
        for (Alliance.Cell cell : Alliance.Cell.values()) cells.put(cell, new CellState());
    }

    public void setAlliance(Alliance newAlliance) {
        if (newAlliance != alliance) {
            alliance = newAlliance;
            clear();
        }
    }

    public Alliance alliance() {
        return alliance;
    }

    /** Olvida todo (por ejemplo, si la posición del robot se reinició). */
    public void clear() {
        for (CellState state : cells.values()) {
            state.known = false;
            state.hasFace = false;
            state.maxTags = 0;
        }
        active = null;
        pending = null;
        lastObservation = null;
    }

    /** Posición aproximada de una CELL antes de verla (el autónomo la conoce del plano). */
    public void setPrior(Alliance.Cell cell, double x, double y) {
        CellState state = cells.get(cell);
        state.known = true;
        state.x = x;
        state.y = y;
        state.lastSeenNanos = 0;
        if (active == null) active = cell;
    }

    /** null = automático (la que se ve arriba). */
    public void setOverride(Alliance.Cell cell) {
        override = cell;
    }

    public Alliance.Cell override() {
        return override;
    }

    /**
     * Procesa lo que vio la cámara en este ciclo.
     *
     * @param turnRateRadS  velocidad de giro del chasis
     * @param turretRateDegS velocidad de la torreta
     */
    public void update(Vision.CellObservation observation, Localization localization,
                       double turnRateRadS, double turretRateDegS) {
        seenThisLoop = false;
        lastObservation = observation;
        if (observation == null) {
            // Sin tags a la vista: guiarse por la ÚLTIMA CELL que vio (con posición guardada),
            // aunque la cámara solo la haya visto un momento (2026-11-26)
            if (override == null) {
                Alliance.Cell latest = null;
                long latestNanos = 0;
                for (Map.Entry<Alliance.Cell, CellState> e : cells.entrySet()) {
                    CellState c = e.getValue();
                    if (c.known && c.lastObservedNanos > latestNanos) {
                        latestNanos = c.lastObservedNanos;
                        latest = e.getKey();
                    }
                }
                if (latest != null && latest != active) {
                    active = latest;
                    pending = null;
                }
            }
            return;
        }
        long now = System.nanoTime();

        cells.get(observation.cell).lastObservedNanos = now;

        // ¿Cambió de CELL? Si la actual no se ha visto en CELL_LOST_S, se cambia de inmediato a la
        // que se ve; si se ven las dos, solo después de ver la otra CELL_SWITCH_S seguidos.
        if (active == null) {
            active = observation.cell;
        } else if (observation.cell != active) {
            long activeObserved = cells.get(active).lastObservedNanos;
            boolean activeLost = activeObserved == 0 || (now - activeObserved) / 1e9 > VisionConstants.CELL_LOST_S;
            if (activeLost) {
                active = observation.cell;
                pending = null;
            } else if (pending != observation.cell) {
                pending = observation.cell;
                pendingSinceNanos = now;
            } else if ((now - pendingSinceNanos) / 1e9 > VisionConstants.CELL_SWITCH_S) {
                active = observation.cell;
                pending = null;
            }
        } else {
            pending = null;
        }

        if (!localization.isAvailable()) return;
        if (VisionConstants.FUSED_AIM) {
            updateFused(observation, localization, turnRateRadS, turretRateDegS, now);
            return;
        }
        if (!observation.hasRange) return;
        if (Math.abs(Math.toDegrees(turnRateRadS)) > VisionConstants.MAX_TURN_RATE_FOR_TARGET_DEG_S) return;
        if (Math.abs(turretRateDegS) > VisionConstants.MAX_TURRET_RATE_FOR_TARGET_DEG_S) return;

        PoseHistory.Sample sample = localization.at(observation.captureNanos);
        if (sample == null) return;
        Vector2D point = observationToField(sample.pose, sample.turretDeg, observation);

        CellState state = cells.get(observation.cell);
        boolean reset = !state.known
                || Math.hypot(point.x() - state.x, point.y() - state.y) > VisionConstants.TARGET_RESET_IN;
        double blend = reset ? 1.0 : VisionConstants.TARGET_BLEND;
        state.x += blend * (point.x() - state.x);
        state.y += blend * (point.y() - state.y);
        state.known = true;
        updateFace(state, sample, observation);
        state.lastSeenNanos = now;
        seenThisLoop = observation.cell == targetCell();
    }

    /**
     * Apuntado fusionado: corrige la posición guardada de la CELL con esta foto.
     *   - Primera vez (con distancia): se toma tal cual.
     *   - El ÁNGULO se corrige SIEMPRE que la cámara ve el tag (es el dato confiable): si la
     *     memoria quedó mal, la torreta regresa al tag en pocas fotos.
     *   - La DISTANCIA (más ruidosa) se corrige poco; un salto de más de OUTLIER_IN se ignora,
     *     salvo que OUTLIER_CONFIRM_FRAMES fotos seguidas coincidan entre sí.
     *   - Foto sin distancia: solo corrige el ángulo.
     *   - Con el chasis o la torreta girando, cada foto corrige menos (ver MOTION_SOFT_DEG_S).
     */
    private void updateFused(Vision.CellObservation observation, Localization localization,
                             double turnRateRadS, double turretRateDegS, long now) {
        PoseHistory.Sample sample = localization.at(observation.captureNanos);
        if (sample == null) return;
        CellState state = cells.get(observation.cell);

        double motion = Math.abs(Math.toDegrees(turnRateRadS)) + Math.abs(turretRateDegS);
        double weight = 1.0 / (1.0 + motion / Math.max(1, VisionConstants.MOTION_SOFT_DEG_S));
        Vector2D axis = axisPosition(sample.pose);

        // Lejos (más de CAMERA_MAX_TRUST_IN) la Limelight se pierde mucho: no se usa la foto y se
        // apunta solo con la memoria del Pinpoint (con sus ajustes de lado y profundidad).
        // Si todavía no hay memoria, se toma la foto de todos modos para tener una.
        double cellRangeIn = observation.hasRange ? observation.horizontalDistanceIn()
                : state.known ? Math.hypot(state.x - axis.x(), state.y - axis.y()) : 0;
        if (state.known && cellRangeIn > VisionConstants.CAMERA_MAX_TRUST_IN) return;

        // Promedio no confiable: se ven menos tags de los normales de esta CELL → el centro brinca.
        // Esa foto no se usa; se apunta con la memoria del Pinpoint (y sus ajustes).
        // Si hace rato (ALL_TAGS_FORGET_S) que no se ven todos, se acepta el número actual como el
        // normal (por si un tag se tapó para siempre o el máximo vino de una detección falsa).
        if (observation.tagCount >= state.maxTags
                || (now - state.maxTagsSeenNanos) / 1e9 > VisionConstants.ALL_TAGS_FORGET_S) {
            state.maxTags = observation.tagCount;
            state.maxTagsSeenNanos = now;
        }
        if (VisionConstants.REQUIRE_ALL_TAGS && state.known && observation.tagCount < state.maxTags) return;

        if (observation.hasRange) {
            Vector2D point = observationToField(sample.pose, sample.turretDeg, observation);
            if (!state.known) {
                state.x = point.x();
                state.y = point.y();
                state.known = true;
                state.disagree = 0;
            } else {
                double memBearing = Math.atan2(state.y - axis.y(), state.x - axis.x());
                double memRange = Math.hypot(state.x - axis.x(), state.y - axis.y());
                double measBearing = Math.atan2(point.y() - axis.y(), point.x() - axis.x());
                double measRange = Math.hypot(point.x() - axis.x(), point.y() - axis.y());

                // Ángulo: siempre
                double bearing = memBearing + VisionConstants.BEARING_BLEND * weight * MathUtil.wrapPi(measBearing - memBearing);

                // Distancia: poco a poco; los saltos grandes deben repetirse para creerlos
                double range = memRange;
                if (Math.abs(measRange - memRange) > VisionConstants.OUTLIER_IN) {
                    boolean sameAsCandidate = state.disagree > 0
                            && Math.abs(measRange - state.candidateRange) < VisionConstants.OUTLIER_IN;
                    state.disagree = sameAsCandidate ? state.disagree + 1 : 1;
                    state.candidateRange = measRange;
                    if (state.disagree >= VisionConstants.OUTLIER_CONFIRM_FRAMES) {
                        range = measRange;
                        state.disagree = 0;
                    }
                } else {
                    state.disagree = 0;
                    range = memRange + VisionConstants.RANGE_BLEND * weight * (measRange - memRange);
                }
                state.x = axis.x() + range * Math.cos(bearing);
                state.y = axis.y() + range * Math.sin(bearing);
            }
        } else {
            // Sin distancia: solo se puede corregir el ángulo de algo que ya se conoce
            if (!state.known) return;
            double memBearing = Math.atan2(state.y - axis.y(), state.x - axis.x());
            double memRange = Math.hypot(state.x - axis.x(), state.y - axis.y());
            if (memRange < 1) return;
            double measBearing = sample.pose.heading() + Math.toRadians(sample.turretDeg + observation.bearingDeg);
            double bearing = memBearing + VisionConstants.BEARING_BLEND * weight * MathUtil.wrapPi(measBearing - memBearing);
            state.x = axis.x() + memRange * Math.cos(bearing);
            state.y = axis.y() + memRange * Math.sin(bearing);
        }
        updateFace(state, sample, observation);
        state.lastSeenNanos = now;
        seenThisLoop = observation.cell == targetCell();
    }

    /** Mezcla hacia dónde mira la CELL (campo) con lo que dice esta foto. */
    private static void updateFace(CellState state, PoseHistory.Sample sample, Vision.CellObservation observation) {
        if (Double.isNaN(observation.faceDeg)) return;
        double measured = sample.pose.heading() + Math.toRadians(sample.turretDeg + observation.faceDeg);
        if (!state.hasFace) {
            state.faceRad = MathUtil.wrapPi(measured);
            state.hasFace = true;
        } else {
            state.faceRad = MathUtil.wrapPi(state.faceRad
                    + VisionConstants.FACE_BLEND * MathUtil.wrapPi(measured - state.faceRad));
        }
    }

    /** Posición del eje de la torreta en el campo, dada la pose del robot. */
    public static Vector2D axisPosition(Pose robot) {
        double heading = robot.heading();
        return Vector2D.cartesian(
                robot.x() + VisionConstants.TURRET_AXIS_FORWARD_IN * Math.cos(heading)
                        - VisionConstants.TURRET_AXIS_LEFT_IN * Math.sin(heading),
                robot.y() + VisionConstants.TURRET_AXIS_FORWARD_IN * Math.sin(heading)
                        + VisionConstants.TURRET_AXIS_LEFT_IN * Math.cos(heading));
    }

    /** Dónde queda en el campo lo que vio la cámara, dado dónde estaban el robot y la torreta. */
    public static Vector2D observationToField(Pose robot, double turretDeg, Vision.CellObservation observation) {
        double heading = robot.heading();
        double axisX = robot.x() + VisionConstants.TURRET_AXIS_FORWARD_IN * Math.cos(heading)
                - VisionConstants.TURRET_AXIS_LEFT_IN * Math.sin(heading);
        double axisY = robot.y() + VisionConstants.TURRET_AXIS_FORWARD_IN * Math.sin(heading)
                + VisionConstants.TURRET_AXIS_LEFT_IN * Math.cos(heading);
        double turretHeading = heading + Math.toRadians(turretDeg);
        double x = axisX + observation.forwardIn * Math.cos(turretHeading) - observation.leftIn * Math.sin(turretHeading);
        double y = axisY + observation.forwardIn * Math.sin(turretHeading) + observation.leftIn * Math.cos(turretHeading);
        return Vector2D.cartesian(x, y);
    }

    /** La CELL a la que se apunta: la del operador si la fijó, si no la que se ve arriba. */
    public Alliance.Cell targetCell() {
        return override != null ? override : active;
    }

    /** Hacia dónde mira la CELL objetivo, en el campo (radianes), o NaN si no se sabe. */
    public double targetFaceRad() {
        Alliance.Cell cell = targetCell();
        if (cell == null) return Double.NaN;
        CellState state = cells.get(cell);
        return state.known && state.hasFace ? state.faceRad : Double.NaN;
    }

    /** Posición de la CELL objetivo, o null si nunca se ha visto. */
    public Vector2D target() {
        Alliance.Cell cell = targetCell();
        if (cell == null) return null;
        CellState state = cells.get(cell);
        return state.known ? Vector2D.cartesian(state.x, state.y) : null;
    }

    /** true si la CELL objetivo se vio hace poco (si no, se apunta solo con odometría). */
    public boolean isFresh() {
        Alliance.Cell cell = targetCell();
        if (cell == null) return false;
        CellState state = cells.get(cell);
        return state.known && state.lastSeenNanos != 0
                && (System.nanoTime() - state.lastSeenNanos) / 1e9 < VisionConstants.TARGET_OLD_S;
    }

    public boolean seenThisLoop() {
        return seenThisLoop;
    }

    /** Lo que se vio en este ciclo (puede no tener distancia), o null. */
    public Vision.CellObservation lastObservation() {
        return lastObservation;
    }
}
