package org.firstinspires.ftc.teamcode.commands;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.ShooterConstants;
import org.firstinspires.ftc.teamcode.config.TurretConstants;
import org.firstinspires.ftc.teamcode.subsystems.Indexer;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.subsystems.Vision;
import org.firstinspires.ftc.teamcode.util.MathUtil;

/**
 * Coordina torreta, shooter y tope. Lo usan el TeleOp y el autónomo.
 *
 * Reglas:
 *   - El tope solo abre si se pide disparar, el shooter está en sus RPM y (en automático) la
 *     torreta está en el objetivo y la distancia está dentro de la tabla. Ya abierto, no se
 *     cierra hasta terminar la ráfaga (ver FeedLatch).
 *   - Si no hay objetivo calculado, se cae a modo manual: la torreta se mueve con el stick y las
 *     RPM salen del preset de distancia elegido por el operador.
 */
public class AimAndShoot {
    public enum Status {
        IDLE("shooter apagado"),
        NO_TARGET("sin objetivo: torreta manual y RPM del preset"),
        SEARCHING("buscando la CELL"),
        TRACKING_ANGLE("viendo la CELL sin distancia: torreta sigue, RPM del preset"),
        AIMING("apuntando"),
        AIMED("en objetivo (ralentí): aprieta R2"),
        SPINNING_UP("subiendo RPM"),
        OUT_OF_RANGE("fuera del rango de la tabla"),
        READY("LISTO"),
        FIRING("DISPARANDO");

        public final String label;
        Status(String label) { this.label = label; }
    }

    private final Turret turret;
    private final Shooter shooter;
    private final Indexer indexer;

    private boolean autoAim = true;
    private boolean shootOnMove = true;
    private double rpmTrim;
    private int presetIndex = 1;
    private boolean holding;
    private double holdDeg;
    private Status status = Status.IDLE;
    private boolean usingSolution;
    private boolean searching;
    private int searchDirection = 1;
    /** Tiempo sin ver la CELL. */
    private final ElapsedTime sinceSeen = new ElapsedTime();

    // Control manual (D-pad): mueve el OBJETIVO de la torreta, no la potencia. Al soltar, la
    // torreta se queda ahí (no regresa) y nunca se pasa del punto donde se soltó.
    private boolean manualHold;
    private double manualTargetDeg;
    private double lastManualSign;
    private final ElapsedTime manualPressTimer = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();
    /** Regla del tope: abre con RPM listas y no cierra hasta terminar la ráfaga. */
    private final FeedLatch feedLatch = new FeedLatch();
    private boolean feeding;

    /** true mientras el tope está abierto (disparando): los intakes empujan a potencia de disparo. */
    public boolean isFeeding() { return feeding; }

    // Recuperación automática: zigzag alrededor de la memoria (ver TurretConstants.RECOVER_*)
    private boolean recovering;
    private int recoverStep;
    private boolean recoverDwelling;
    private double recoverCenterDeg;
    /** Objetivo del barrido: avanza a RECOVER_RATE_DEG_S hacia el paso actual. */
    private double recoverTargetDeg;
    private final ElapsedTime lostTimer = new ElapsedTime();
    private final ElapsedTime recoverStepTimer = new ElapsedTime();
    private final ElapsedTime recoverDwellTimer = new ElapsedTime();

    /** El piloto pidió buscar (R3): el barrido corre aunque RECOVER_ENABLED sea false. */
    private boolean manualSearch, searchRequested;

    /** R3: empieza a buscar; si ya está buscando, cancela. */
    public void toggleSearch() {
        searchRequested = true;
    }

    public boolean isSearching() {
        return searching || recovering;
    }

    public AimAndShoot(Turret turret, Shooter shooter, Indexer indexer) {
        this.turret = turret;
        this.shooter = shooter;
        this.indexer = indexer;
    }

    public void setAutoAim(boolean enabled) { autoAim = enabled; }

    /** Tiro seguro (Share): torreta fija en SAFE_TURRET_DEG, sin tracking, RPM de SAFE_DISTANCE_IN. */
    private boolean safeShot;
    /**
     * Autónomo: dispara aunque la distancia calculada salga fuera de la tabla (usa las RPM del
     * extremo más cercano). Log 03:49: en el mismo punto la distancia salió 39 in en el 1.er tiro y
     * 27 in en el 2.º, y por "fuera de rango" no disparó.
     */
    private boolean allowOutOfRange;
    public void setAllowOutOfRange(boolean allow) { allowOutOfRange = allow; }
    public void toggleSafeShot() { safeShot = !safeShot; }
    public boolean isSafeShot() { return safeShot; }
    public boolean autoAim() { return autoAim; }
    public void setShootOnMove(boolean enabled) { shootOnMove = enabled; }
    public boolean shootOnMove() { return shootOnMove; }
    public double rpmTrim() { return rpmTrim; }

    public void adjustTrim(int steps) {
        rpmTrim = MathUtil.clamp(rpmTrim + steps * ShooterConstants.RPM_TRIM_STEP,
                -ShooterConstants.RPM_TRIM_MAX, ShooterConstants.RPM_TRIM_MAX);
    }

    public void cyclePreset(int direction) {
        int count = ShooterConstants.MANUAL_PRESET_DISTANCE_IN.length;
        if (count == 0) return;
        presetIndex = ((presetIndex + direction) % count + count) % count;
    }

    public double presetDistance() {
        double[] presets = ShooterConstants.MANUAL_PRESET_DISTANCE_IN;
        if (presets.length == 0) return 0;
        return presets[Math.min(presetIndex, presets.length - 1)];
    }

    public int presetIndex() { return presetIndex; }

    /**
     * Una vez por ciclo.
     *
     * @param solution        tiro calculado (puede ser inválido); da las RPM y, sin tag a la
     *                        vista, hacia dónde apuntar con la memoria del Pinpoint
     * @param observation     lo que la cámara ve en este ciclo, o null
     * @param cameraTurretDeg ángulo de torreta que pide la cámara directo (NaN = no usar la
     *                        cámara directo: no la ve, o se apunta con la memoria fusionada)
     * @param tagSeen         la cámara ve la CELL en este ciclo
     * @param chassisRateDegS giro del chasis (antihorario +), para que la torreta lo contrarreste
     * @param manualTurret    torreta a mano: positivo = antihorario, negativo = horario, 0 = suelto
     *                        (solo importa el signo: mueve el objetivo, ver MANUAL_*)
     * @param spinUp       mantener el shooter en RPM
     * @param fire         disparar (abre el tope cuando todo está listo)
     */
    public void update(ShotSolver.Solution solution, Vision.CellObservation observation,
                       double cameraTurretDeg, boolean tagSeen, double chassisRateDegS,
                       double manualTurret, boolean spinUp, boolean fire) {
        usingSolution = autoAim && solution.valid && !safeShot;
        if (safeShot) cameraTurretDeg = Double.NaN;   // sin tracking
        boolean seenNow = !Double.isNaN(cameraTurretDeg);
        boolean angleOnly = autoAim && !usingSolution && observation != null && !observation.hasRange;

        // ---------- Torreta ----------
        // 1) Si la cámara ve la CELL, manda la cámara (lo más confiable). Cada foto actualiza
        //    además la posición de la CELL guardada con el Pinpoint (TargetTracker).
        // 2) Si no la ve, apunta a donde el Pinpoint recuerda que está la CELL, sin límite de
        //    tiempo, hasta que la cámara vuelva a verla.
        // 3) Si ya apunta a la memoria y aun así no ve nada, la memoria está mal: busca CERCA,
        //    en zigzag que se abre (RECOVER_*), hasta ver un tag. Todo automático.
        // 4) Solo si SEARCH_ENABLED: barrido completo del rango (lógica vieja, apagada).
        if (tagSeen) sinceSeen.reset();
        double dt = Math.min(loopTimer.seconds(), 0.1);
        loopTimer.reset();

        // ---------- Manual (D-pad) ----------
        // Un toque = MANUAL_TAP_DEG. Mantenido = se mueve a MANUAL_RATE_DEG_S. Al soltar se queda
        // donde quedó hasta que la cámara vea la CELL (entonces vuelve el automático). Con el
        // automático apagado (✕), se queda en manual.
        double manualSign = Math.signum(manualTurret);
        boolean manualPressed = manualSign != 0;
        double manualRate = 0;
        if (manualPressed) {
            if (manualSign != lastManualSign) {
                double from = manualHold ? manualTargetDeg : turret.angleDeg();
                manualTargetDeg = from + manualSign * TurretConstants.MANUAL_TAP_DEG;
                manualPressTimer.reset();
            } else if (manualPressTimer.seconds() > TurretConstants.MANUAL_REPEAT_DELAY_S) {
                manualRate = manualSign * TurretConstants.MANUAL_RATE_DEG_S;
                manualTargetDeg += manualRate * dt;
            }
            manualTargetDeg = Math.max(Turret.lowLimit(), Math.min(Turret.highLimit(), manualTargetDeg));
            manualHold = true;
        } else if (manualHold && autoAim && tagSeen) {
            manualHold = false;   // la cámara ya ve la CELL: vuelve el automático
        }
        lastManualSign = manualSign;

        // ---------- Recuperación (automática si RECOVER_ENABLED; si no, solo con R3) ----------
        if (searchRequested) {
            searchRequested = false;
            if (recovering && manualSearch) {
                recovering = false;              // segunda vez: cancelar
                manualSearch = false;
            } else if (autoAim && TurretConstants.RECOVER_OFFSETS_DEG.length > 0) {
                manualSearch = true;
                startRecovery();
            }
        }
        boolean tooFar = usingSolution && solution.distanceIn > TurretConstants.RECOVER_MAX_RANGE_IN;
        if (!autoAim || manualHold || tagSeen || fire || TurretConstants.RECOVER_OFFSETS_DEG.length == 0) {
            recovering = false;                  // la encontró, o el piloto tomó el control
            manualSearch = false;
            lostTimer.reset();
        } else if (manualSearch) {
            // búsqueda pedida por el piloto: sigue hasta ver un tag o cancelar con R3
        } else if (!TurretConstants.RECOVER_ENABLED || tooFar) {
            recovering = false;
            lostTimer.reset();
        } else if (!recovering) {
            // Con memoria: si ya apunta a ella, busca después de RECOVER_AFTER_S. Si no logra
            // llegar (atorada o ángulo raro), busca de todos modos después de RECOVER_AFTER_STUCK_S.
            // Sin memoria: después de SEARCH_AFTER_S.
            double wait = !usingSolution ? TurretConstants.SEARCH_AFTER_S
                    : turret.isOnTarget() ? TurretConstants.RECOVER_AFTER_S : TurretConstants.RECOVER_AFTER_STUCK_S;
            if (lostTimer.seconds() > wait) startRecovery();
        }

        if (!TurretConstants.SEARCH_ENABLED || !autoAim || manualHold || tagSeen || recovering) {
            searching = false;
        } else if (!searching) {
            double patience = usingSolution ? TurretConstants.ODOM_TRUST_S : TurretConstants.SEARCH_AFTER_S;
            if (sinceSeen.seconds() > patience) {
                searching = true;
                // Empieza barriendo hacia el lado con más recorrido
                double middle = (TurretConstants.SEARCH_MIN_DEG + TurretConstants.SEARCH_MAX_DEG) / 2;
                searchDirection = turret.angleDeg() < middle ? 1 : -1;
            }
        }

        if (safeShot) {
            // Tiro seguro: ángulo fijo, sin seguir a la CELL
            turret.setTarget(turret.chooseAngle(TurretConstants.SAFE_TURRET_DEG), 0);
            holding = false;
            searching = false;
            recovering = false;
        } else if (manualHold) {
            turret.setTarget(manualTargetDeg, manualRate);
            holding = false;
        } else if (autoAim && seenNow) {
            // Ángulo de la cámara (ya con el adelanto por movimiento). La velocidad pedida es la
            // del tiro calculado (giro del chasis + avance del robot); sin él, solo el giro.
            double rate = usingSolution ? solution.turretRateDegS : -chassisRateDegS;
            turret.setTarget(turret.chooseAngle(cameraTurretDeg), rate);
            holding = false;
        } else if (recovering) {
            // Zigzag alrededor de la memoria (se mueve con el robot) o de donde empezó a buscar
            double[] offsets = TurretConstants.RECOVER_OFFSETS_DEG;
            if (recoverStep >= offsets.length) recoverStep = 0;
            double center = usingSolution ? solution.turretDeg : recoverCenterDeg;
            double baseRate = usingSolution ? solution.turretRateDegS : 0;
            // El objetivo avanza despacio hacia el paso (no brinca): así la cámara alcanza a ver
            double goal = turret.chooseAngle(center + offsets[recoverStep]);
            double maxStep = TurretConstants.RECOVER_RATE_DEG_S * dt;
            double move = Math.max(-maxStep, Math.min(maxStep, goal - recoverTargetDeg));
            recoverTargetDeg += move;
            boolean targetArrived = Math.abs(goal - recoverTargetDeg) < 0.5;
            double rate = targetArrived ? baseRate : Math.signum(move) * TurretConstants.RECOVER_RATE_DEG_S;
            turret.setTarget(recoverTargetDeg, rate);
            if (!targetArrived) recoverStepTimer.reset();   // el tiempo límite cuenta desde que el objetivo llegó
            if (!recoverDwelling) {
                if (targetArrived && turret.isOnTarget()) {
                    recoverDwelling = true;
                    recoverDwellTimer.reset();
                } else if (recoverStepTimer.seconds() > TurretConstants.RECOVER_STEP_TIMEOUT_S) {
                    recoverStep = (recoverStep + 1) % offsets.length;
                    recoverStepTimer.reset();
                }
            } else if (recoverDwellTimer.seconds() > TurretConstants.RECOVER_DWELL_S) {
                recoverStep = (recoverStep + 1) % offsets.length;
                recoverDwelling = false;
                recoverStepTimer.reset();
            }
            holding = false;
        } else if (searching) {
            // Barre de un extremo al otro; cambia de sentido al llegar a cada uno
            if (turret.angleDeg() >= TurretConstants.SEARCH_MAX_DEG) searchDirection = -1;
            else if (turret.angleDeg() <= TurretConstants.SEARCH_MIN_DEG) searchDirection = 1;
            turret.setManualPower(searchDirection * TurretConstants.SEARCH_POWER);
            holding = false;
        } else if (usingSolution) {
            turret.setTarget(turret.chooseAngle(solution.turretDeg), solution.turretRateDegS);
            holding = false;
        } else {
            if (!holding) {
                holdDeg = turret.angleDeg();
                holding = true;
            }
            turret.setTarget(holdDeg, 0);
        }

        // ---------- Tope ----------
        // Abre solo con el shooter en sus RPM (y, en automático, la torreta en el objetivo). Ya
        // abierto, no se cierra hasta terminar la ráfaga (FEED_BURST_S): salen las 4 pelotas sin
        // que el tope les corte la trayectoria.
        boolean aimed = safeShot ? (turret.isOnTarget() || !turret.isAvailable())
                : !usingSolution || (turret.isOnTarget() && (solution.inRange || allowOutOfRange)) || !turret.isAvailable();
        boolean feed = feedLatch.update(fire, shooter.isReady() && aimed);
        indexer.setOpen(feed);
        feeding = feed;

        // ---------- Shooter ----------
        // Disparando (o con el tope abierto): RPM completas del tiro. Con objetivo pero sin
        // disparar: ralentí (ahorra batería y sube rápido al apretar). Sin nada: apagado.
        boolean firing = fire || feed;
        boolean shooterOn = spinUp || firing;
        if (!shooterOn) {
            shooter.off();
        } else if (!firing) {
            shooter.setTargets(ShooterConstants.IDLE_RPM, ShooterConstants.IDLE_RPM);
        } else if (usingSolution) {
            shooter.setTargets(solution.rpmLeft, solution.rpmRight);
        } else {
            double[] rpm = ShotSolver.rpmFor(safeShot ? ShooterConstants.SAFE_DISTANCE_IN : presetDistance());
            shooter.setTargets(rpm[0] + rpmTrim, rpm[1] + rpmTrim);
        }

        // ---------- Estado para el piloto ----------
        if (feed) {
            status = Status.FIRING;
        } else if (safeShot) {
            // Tiro seguro: listo cuando la torreta llegó al ángulo fijo y el shooter a sus RPM
            status = !turret.isOnTarget() ? Status.AIMING : !shooter.isReady() ? Status.SPINNING_UP : Status.READY;
        } else if (searching || recovering) {
            status = Status.SEARCHING;
        } else if (!usingSolution) {
            status = !shooterOn ? Status.IDLE : angleOnly ? Status.TRACKING_ANGLE : Status.NO_TARGET;
        } else if (!solution.inRange) {
            status = Status.OUT_OF_RANGE;
        } else if (!turret.isOnTarget()) {
            status = Status.AIMING;
        } else if (!fire) {
            status = Status.AIMED;          // en objetivo, en ralentí: aprieta R2
        } else if (!shooter.isReady()) {
            status = Status.SPINNING_UP;
        } else {
            status = Status.READY;
        }
    }

    private void startRecovery() {
        recovering = true;
        recoverStep = 0;
        recoverDwelling = false;
        recoverStepTimer.reset();
        recoverCenterDeg = turret.angleDeg();
        recoverTargetDeg = turret.angleDeg();
    }

    public Status status() {
        return status;
    }

    /** true si se está apuntando con el tiro calculado (no con el preset). */
    public boolean isUsingSolution() {
        return usingSolution;
    }

    public void addTelemetry(Telemetry telemetry, ShotSolver.Solution solution) {
        telemetry.addData("Tiro", "%s  |  auto %s  movimiento %s  ajuste %+.0f RPM",
                status.label, autoAim ? "ON" : "OFF", shootOnMove ? "ON" : "OFF", rpmTrim);
        if (usingSolution) {
            telemetry.addData("Solución", "%.0f in  torreta %.1f°  RPM %.0f / %.0f  vuelo %.2f s",
                    solution.distanceIn, solution.turretDeg, solution.rpmLeft, solution.rpmRight, solution.timeOfFlightS);
        } else {
            telemetry.addData("Preset", "%d: %.0f in", presetIndex + 1, presetDistance());
        }
    }
}
