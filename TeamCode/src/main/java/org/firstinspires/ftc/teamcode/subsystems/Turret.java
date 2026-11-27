package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServoImplEx;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.RobotMap;
import org.firstinspires.ftc.teamcode.config.TurretConfig;
import org.firstinspires.ftc.teamcode.config.TurretConstants;
import org.firstinspires.ftc.teamcode.util.MathUtil;

/**
 * Torreta: 2 Axon MINI MK2 en modo continuo (CR) sobre el mismo eje, GEAR_RATIO (~2.82) vueltas de servo = 1 de
 * torreta. El ángulo sale del encoder izquierdo (4.º cable); el derecho se compara con él.
 *
 * Ángulos en grados de torreta desde el FRENTE del robot (0° = hacia la flower; home = +90°).
 * Positivo = antihorario. Rango con la cadena portacables: 65° a 450° (25° horario y 360° antihorario desde home).
 */
public class Turret implements Subsystem {
    public enum Mode { OFF, MANUAL, POSITION }

    private final CRServoImplEx left, right;
    private final TurretEncoder encoderLeft, encoderRight;
    /** El encoder que manda ahora: el izquierdo, salvo que pierda la señal (entonces el derecho). */
    private TurretEncoder primary;
    private final ElapsedTime leftDeadTimer = new ElapsedTime(), rightDeadTimer = new ElapsedTime();
    private final ElapsedTime leftOkTimer = new ElapsedTime(), rightOkTimer = new ElapsedTime();
    private boolean leftNeedsResync, rightNeedsResync;
    private int encoderFailovers;
    private final boolean available;
    private int startTurns;

    /** Tiempo para que el Axon empiece a mandar su posición después de recibir señal. */
    private static final long ENCODER_WAKE_MS = 300;

    private Mode mode = Mode.OFF;
    private double manualPower;
    private double targetDeg, targetRateDegS;

    private double angleDeg, rateDegS, lastAngleDeg;
    private final ElapsedTime rateTimer = new ElapsedTime();
    private boolean hasLastAngle;
    private double appliedPower;

    // Fallas
    private boolean wrongDirection;
    private boolean stalled;
    private boolean mismatch;
    private final ElapsedTime wrongTimer = new ElapsedTime();
    private final ElapsedTime wrongCooldown = new ElapsedTime();
    private int wrongDirectionCount;
    private double stallReferenceDeg;
    private final ElapsedTime stallTimer = new ElapsedTime();
    private final ElapsedTime mismatchTimer = new ElapsedTime();

    /** @param hintDeg ángulo esperado al iniciar (desde el frente): 90 si la torreta está en home. */
    public Turret(HardwareCheck hardware, double hintDeg) {
        left = hardware.get(CRServoImplEx.class, RobotMap.TURRET_LEFT, "Continuous Rotation Servo, Control Hub servo 4");
        right = hardware.get(CRServoImplEx.class, RobotMap.TURRET_RIGHT, "Continuous Rotation Servo, Expansion Hub servo 1");
        AnalogInput inputLeft = hardware.get(AnalogInput.class, RobotMap.TURRET_ENCODER_LEFT, "Analog Input, Control Hub analógico 0");
        AnalogInput inputRight = hardware.get(AnalogInput.class, RobotMap.TURRET_ENCODER_RIGHT, "Analog Input, Expansion Hub analógico 2");

        // El Axon solo manda su posición (4.º cable) mientras recibe pulso: sin señal da 0 V.
        // Los servos se quedan siempre con señal; "apagado" = potencia 0 (detenido).
        PwmControl.PwmRange crRange = new PwmControl.PwmRange(TurretConfig.CR_PWM_MIN_US, TurretConfig.CR_PWM_MAX_US);
        for (CRServoImplEx servo : new CRServoImplEx[]{left, right}) {
            if (servo == null) continue;
            servo.setPwmRange(crRange);
            servo.setPower(0);
            servo.setPwmEnable();
        }
        try {
            Thread.sleep(ENCODER_WAKE_MS);   // a que la lectura del encoder se estabilice
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }

        // Los encoders cuentan desde home
        double hintFromHome = hintDeg - TurretConfig.HOME_DEG;
        encoderLeft = inputLeft == null ? null : new TurretEncoder(inputLeft, TurretConfig.LEFT_ENCODER_REVERSED,
                TurretConfig.LEFT_ENCODER_V_MIN, TurretConfig.LEFT_ENCODER_V_MAX, TurretConfig.LEFT_HOME_VOLTAGE, hintFromHome,
                TurretConfig.HOME_AT_INIT);
        encoderRight = inputRight == null ? null : new TurretEncoder(inputRight, TurretConfig.RIGHT_ENCODER_REVERSED,
                TurretConfig.RIGHT_ENCODER_V_MIN, TurretConfig.RIGHT_ENCODER_V_MAX, TurretConfig.RIGHT_HOME_VOLTAGE, hintFromHome,
                TurretConfig.HOME_AT_INIT);
        primary = encoderLeft != null ? encoderLeft : encoderRight;
        // Si el izquierdo arranca sin señal (~0 V) y el derecho sí tiene, manda el derecho
        if (encoderLeft != null && encoderRight != null && isDead(encoderLeft) && !isDead(encoderRight)) {
            primary = encoderRight;
            leftNeedsResync = true;
        }

        // Se puede mover con un solo servo, pero sin ningún encoder no hay control seguro
        available = (left != null || right != null) && primary != null;

        if (primary != null && TurretConfig.HOME_AT_INIT) chooseStartTurn(hintFromHome);
        if (primary != null) {
            angleDeg = TurretConfig.HOME_DEG + primary.turretDeg();
            lastAngleDeg = angleDeg;
        }
    }

    /**
     * La torreta apunta en la dirección de la pista, pero con 400° de recorrido esa dirección puede
     * ser la pista o la pista ± una vuelta completa (p. ej. home = 90° o 450°, con la cadena
     * enrollada). El encoder solo distingue dentro de una vuelta de servo (~134° de torreta), pero
     * una vuelta de torreta (360°) le sale como ~43° de diferencia: con la calibración se elige la
     * vuelta que mejor coincide.
     */
    private void chooseStartTurn(double hintFromHome) {
        double turn = 360.0 / TurretConfig.GEAR_RATIO;   // una vuelta de servo, en grados de torreta
        double correction = primary.initCorrectionDeg();   // pista - calibración (vuelta 0)
        int bestTurns = 0;
        double bestResidual = Double.NaN;
        for (int turns = -1; turns <= 1; turns++) {
            double candidate = TurretConfig.HOME_DEG + hintFromHome + 360.0 * turns;
            if (candidate < TurretConfig.MIN_DEG - 1 || candidate > TurretConfig.MAX_DEG + 1) continue;
            double residual = wrapTo(correction + 360.0 * turns, turn);
            if (Double.isNaN(bestResidual) || Math.abs(residual) < Math.abs(bestResidual)) {
                bestResidual = residual;
                bestTurns = turns;
            }
        }
        if (Double.isNaN(bestResidual)) return;
        startTurns = bestTurns;
        double start = hintFromHome + 360.0 * bestTurns;
        if (encoderLeft != null) encoderLeft.rebase(start, bestResidual);
        if (encoderRight != null) encoderRight.rebase(start, bestResidual);
    }

    /** value llevado a [-period/2, period/2). */
    private static double wrapTo(double value, double period) {
        double wrapped = value % period;
        if (wrapped >= period / 2) wrapped -= period;
        if (wrapped < -period / 2) wrapped += period;
        return wrapped;
    }

    private static boolean isDead(TurretEncoder encoder) {
        return encoder.voltage() < TurretConfig.ENCODER_DEAD_V;
    }

    /**
     * Si un encoder pierde la señal (~0 V: 4.º cable suelto o servo sin pulso), su cuenta de vueltas
     * se descompone: se deja de usar y manda el otro. Cuando vuelve a tener señal un rato, se
     * re-sincroniza con el bueno (toma su mismo ángulo) y el izquierdo vuelve a mandar.
     */
    private void checkEncoderSignals() {
        if (encoderLeft == null || encoderRight == null) return;
        boolean leftDead = isDead(encoderLeft), rightDead = isDead(encoderRight);
        if (!leftDead) leftDeadTimer.reset(); else leftOkTimer.reset();
        if (!rightDead) rightDeadTimer.reset(); else rightOkTimer.reset();
        boolean leftLost = leftDeadTimer.seconds() > TurretConfig.ENCODER_DEAD_S;
        boolean rightLost = rightDeadTimer.seconds() > TurretConfig.ENCODER_DEAD_S;
        if (leftLost) leftNeedsResync = true;
        if (rightLost) rightNeedsResync = true;

        if (primary == encoderLeft && leftLost && !rightLost && !rightNeedsResync) {
            primary = encoderRight;
            encoderFailovers++;
        } else if (primary == encoderRight && rightLost && !leftLost && !leftNeedsResync) {
            primary = encoderLeft;
            encoderFailovers++;
        }

        // Re-sincronizar el que se cayó, ya con señal estable, con el que está mandando
        if (leftNeedsResync && primary == encoderRight && leftOkTimer.seconds() > TurretConfig.ENCODER_RECOVER_S) {
            encoderLeft.rebase(encoderRight.turretDeg(), encoderLeft.initCorrectionDeg());
            leftNeedsResync = false;
            primary = encoderLeft;   // el izquierdo vuelve a mandar
        }
        if (rightNeedsResync && primary == encoderLeft && rightOkTimer.seconds() > TurretConfig.ENCODER_RECOVER_S) {
            encoderRight.rebase(encoderLeft.turretDeg(), encoderRight.initCorrectionDeg());
            rightNeedsResync = false;
        }
    }

    /** Cuántas veces se cambió de encoder por pérdida de señal (para el log). */
    public int encoderFailovers() {
        return encoderFailovers;
    }

    /** "izq" o "der": el encoder que manda ahora. */
    public String primaryName() {
        return primary == encoderRight ? "der" : "izq";
    }

    /** Vueltas completas respecto a la pista con las que arrancó (0 = normal, 1 = cadena enrollada). */
    public int startTurns() {
        return startTurns;
    }

    @Override
    public boolean isAvailable() {
        return available;
    }

    /** Límite inferior usable (con margen). */
    public static double lowLimit() {
        return TurretConfig.MIN_DEG + TurretConfig.LIMIT_MARGIN_DEG;
    }

    /** Límite superior usable (con margen). */
    public static double highLimit() {
        return TurretConfig.MAX_DEG - TurretConfig.LIMIT_MARGIN_DEG;
    }

    /** Lee los encoders. Llamar una vez por ciclo antes de decidir qué hacer. */
    public void readSensors() {
        if (encoderLeft != null) encoderLeft.read();
        if (encoderRight != null) encoderRight.read();
        if (primary == null) return;
        checkEncoderSignals();
        angleDeg = TurretConfig.HOME_DEG + primary.turretDeg();
        double dt = rateTimer.seconds();
        rateTimer.reset();
        if (hasLastAngle && dt > 1e-4) {
            rateDegS = MathUtil.lowPass(rateDegS, (angleDeg - lastAngleDeg) / dt, 0.5);
        }
        lastAngleDeg = angleDeg;
        hasLastAngle = true;

        if (encoderLeft != null && encoderRight != null
                && Math.abs(encoderLeft.turretDeg() - encoderRight.turretDeg()) > TurretConfig.ENCODER_MISMATCH_DEG) {
            mismatch = mismatchTimer.seconds() > TurretConstants.MISMATCH_PERSIST_S;
        } else {
            mismatchTimer.reset();
            mismatch = false;
        }
    }

    /**
     * De todos los ángulos equivalentes (cada 360°) al pedido, el que cabe en el rango.
     *
     * Se elige el más cercano al OBJETIVO ANTERIOR (no a la posición actual): así, cuando el tag
     * cruza un límite y la torreta tiene que darse la vuelta por el otro lado, termina la vuelta
     * en lugar de cambiar de idea a medio camino (eso la hacía temblar). Si no había objetivo
     * anterior, se usa la posición actual.
     */
    public double chooseAngle(double desiredDeg) {
        if (!allowFullTurn) {
            // Autónomo: nunca la vuelta larga. Va por el lado corto hasta el límite; lo que falte
            // (shortfallDeg) lo gira el chasis.
            double shortWay = angleDeg + MathUtil.wrap180(desiredDeg - angleDeg);
            // Log 03:49: con el objetivo a 70.2° (junto al límite) la zona lenta le bajaba la potencia
            // a 0.06 y se quedaba en 74.4°, sin llegar nunca: no disparaba. Se deja un margen.
            double keepOut = TurretConstants.AUTO_LIMIT_KEEPOUT_DEG;
            double chosen = Range.clip(shortWay, lowLimit() + keepOut, highLimit() - keepOut);
            shortfallDeg = shortWay - chosen;
            return chosen;
        }
        shortfallDeg = 0;
        double reference = mode == Mode.POSITION ? targetDeg : angleDeg;
        double wrapped = MathUtil.wrap180(desiredDeg);
        double best = Double.NaN;
        for (int turns = -2; turns <= 2; turns++) {
            double candidate = wrapped + 360.0 * turns;
            if (candidate < lowLimit() || candidate > highLimit()) continue;
            if (Double.isNaN(best) || Math.abs(candidate - reference) < Math.abs(best - reference)) {
                best = candidate;
            }
        }
        return Double.isNaN(best) ? Range.clip(wrapped, lowLimit(), highLimit()) : best;
    }

    /** false = nunca da la vuelta larga (autónomo): se queda en el límite y avisa cuánto falta. */
    private boolean allowFullTurn = true;
    /** Grados que le faltaron a la torreta por el límite (+ = antihorario). 0 si llegó. */
    private double shortfallDeg = 0;

    public void setAllowFullTurn(boolean allow) {
        allowFullTurn = allow;
        if (allow) shortfallDeg = 0;
    }

    /** Grados que la torreta no alcanza por su límite: los tiene que girar el chasis (+ = antihorario). */
    public double shortfallDeg() {
        return shortfallDeg;
    }

    /** Ir a un ángulo (ya dentro del rango), con la velocidad a la que se mueve el objetivo. */
    public void setTarget(double deg, double rateDegS) {
        mode = Mode.POSITION;
        targetDeg = Range.clip(deg, lowLimit(), highLimit());
        targetRateDegS = rateDegS;
    }

    /** Potencia directa (-1 a 1, positivo = antihorario), respetando límites y fallas. */
    public void setManualPower(double power) {
        mode = Mode.MANUAL;
        manualPower = Range.clip(power, -1, 1) * TurretConstants.MANUAL_MAX_POWER;
    }

    /** Torreta detenida (potencia 0, pero con señal para que los encoders sigan leyendo). */
    public void disable() {
        mode = Mode.OFF;
    }

    /** Borra las fallas al momento (sin esperar el reintento automático). */
    public void clearFaults() {
        wrongDirection = false;
        stalled = false;
        wrongTimer.reset();
    }

    /** Cuántas veces ha saltado la falla de dirección (si sube seguido, algo está mal de verdad). */
    public int wrongDirectionCount() {
        return wrongDirectionCount;
    }

    @Override
    public void periodic() {
        if (!available) return;

        double power;
        switch (mode) {
            case POSITION:
                power = positionControl();
                break;
            case MANUAL:
                power = manualPower;
                break;
            default:
                power = 0;
        }

        power = applyLimits(power);
        power = applyFaultChecks(power);
        appliedPower = power;

        if (left != null) left.setPower(TurretConfig.LEFT_REVERSED ? -power : power);
        if (right != null) right.setPower(TurretConfig.RIGHT_REVERSED ? -power : power);
    }

    private double positionControl() {
        double error = targetDeg - angleDeg;
        double power = TurretConstants.KV * targetRateDegS
                + TurretConstants.KP * error
                + TurretConstants.KD * (targetRateDegS - rateDegS);
        if (Math.abs(error) > TurretConstants.DEADBAND_DEG) {
            power += Math.copySign(TurretConstants.KS, error);
        }
        return Range.clip(power, -TurretConstants.MAX_POWER, TurretConstants.MAX_POWER);
    }

    /** Nunca empuja más allá de un límite; cerca de él, empuja más suave. */
    private double applyLimits(double power) {
        if (power > 0) {
            double room = highLimit() - angleDeg;
            if (room <= 0) return 0;
            if (room < TurretConstants.SLOW_ZONE_DEG) power *= Math.max(0.2, room / TurretConstants.SLOW_ZONE_DEG);
        } else if (power < 0) {
            double room = angleDeg - lowLimit();
            if (room <= 0) return 0;
            if (room < TurretConstants.SLOW_ZONE_DEG) power *= Math.max(0.2, room / TurretConstants.SLOW_ZONE_DEG);
        }
        return power;
    }

    /**
     * Revisa fallas, pero NUNCA corta la potencia: en un match es peor una torreta bloqueada que
     * un aviso. Lo único que limita la potencia es applyLimits (no pasar de los topes de la cadena).
     * Las fallas se muestran en pantalla para revisarlas después.
     */
    private double applyFaultChecks(double power) {
        // Dirección: con potencia firme en un sentido, la torreta se mueve claramente al otro
        // durante un rato (un frenado por inercia dura menos y no cuenta)
        boolean opposite = Math.abs(power) >= TurretConstants.WRONG_DIRECTION_POWER
                && Math.signum(power) * rateDegS < -TurretConstants.WRONG_DIRECTION_RATE_DEG_S;
        if (!opposite) {
            wrongTimer.reset();
            if (wrongCooldown.seconds() > TurretConstants.WRONG_DIRECTION_RETRY_S) wrongDirection = false;
        } else if (!wrongDirection && wrongTimer.seconds() > TurretConstants.WRONG_DIRECTION_TIME_S) {
            wrongDirection = true;
            wrongDirectionCount++;
            wrongCooldown.reset();
        }

        // Atorada: mucha potencia y no se mueve (solo aviso)
        if (Math.abs(power) >= TurretConstants.STALL_POWER) {
            if (Math.abs(angleDeg - stallReferenceDeg) > TurretConstants.STALL_DEG) {
                stallReferenceDeg = angleDeg;
                stallTimer.reset();
                stalled = false;
            } else if (stallTimer.seconds() > TurretConstants.STALL_TIME_S) {
                stalled = true;
            }
        } else {
            stallReferenceDeg = angleDeg;
            stallTimer.reset();
            stalled = false;
        }
        return power;
    }

    public double angleDeg() { return angleDeg; }

    /** Cuánto difería la calibración del ángulo de inicio (ver TurretEncoder.initCorrectionDeg). */
    public double initCorrectionDeg() { return primary == null ? 0 : primary.initCorrectionDeg(); }

    /**
     * Línea para la pantalla de INIT: confirma el ángulo de inicio y avisa si la calibración
     * no coincidía (torreta fuera de home o engrane recorrido).
     */
    public void addInitTelemetry(Telemetry telemetry) {
        if (!available) return;
        double correction = initCorrectionDeg();
        if (TurretConfig.HOME_AT_INIT && startTurns != 0) {
            telemetry.addLine(String.format(java.util.Locale.US,
                    "AVISO torreta: está a %s vuelta de home (cadena %s): arranca en %.0f°. Funciona, pero mejor regrésala.",
                    startTurns > 0 ? "una" : "menos una", startTurns > 0 ? "enrollada" : "al revés", angleDeg));
        }
        if (TurretConfig.HOME_AT_INIT && Math.abs(correction) > TurretConfig.INIT_CORRECTION_WARN_DEG) {
            telemetry.addLine(String.format(java.util.Locale.US,
                    "AVISO torreta: difiere %.0f° de la calibración. ¿Está en home? Si sí, ignora esto.", correction));
        } else {
            telemetry.addData("Torreta", "%.0f° al iniciar (calibración %+.0f°)", angleDeg, correction);
        }
    }
    public double rateDegS() { return rateDegS; }
    public double targetDeg() { return targetDeg; }
    public Mode mode() { return mode; }
    public double appliedPower() { return appliedPower; }

    /** En el objetivo: cerca del ángulo pedido y casi a la misma velocidad. */
    public boolean isOnTarget() {
        return available && mode == Mode.POSITION
                && Math.abs(targetDeg - angleDeg) < TurretConstants.ON_TARGET_DEG
                && Math.abs(rateDegS - targetRateDegS) < TurretConstants.ON_TARGET_RATE_DEG_S;
    }

    public boolean hasFault() { return wrongDirection || stalled; }
    public boolean isWrongDirection() { return wrongDirection; }
    public boolean isStalled() { return stalled; }
    public boolean isEncoderMismatch() { return mismatch; }

    /** Diferencia entre encoders (grados), o NaN si falta uno. */
    public double encoderDifference() {
        if (encoderLeft == null || encoderRight == null) return Double.NaN;
        return encoderRight.turretDeg() - encoderLeft.turretDeg();
    }

    public boolean hasBothEncoders() {
        return encoderLeft != null && encoderRight != null;
    }

    public boolean hasBothServos() {
        return left != null && right != null;
    }

    /** Voltaje del encoder principal (para detectar cable suelto). */
    public double primaryVoltage() {
        return primary != null ? primary.voltage() : 0;
    }

    /** Voltaje del encoder derecho (para el registro), o NaN si falta. */
    public double rightVoltage() {
        return encoderRight != null ? encoderRight.voltage() : Double.NaN;
    }

    /** Voltaje del encoder izquierdo (para el registro), o NaN si falta. */
    public double leftVoltage() {
        return encoderLeft != null ? encoderLeft.voltage() : Double.NaN;
    }

    @Override
    public void stop() {
        disable();
        periodic();
    }

    @Override
    public void addTelemetry(Telemetry telemetry) {
        if (!available) {
            telemetry.addData("Torreta", "FALTA HARDWARE (servo o encoder)");
            return;
        }
        String state = wrongDirection ? "FALLA: dirección" : stalled ? "ATORADA" : mode.toString();
        telemetry.addData("Torreta", "%s  %.1f° → %.1f°  %.0f°/s  pot %.2f",
                state, angleDeg, targetDeg, rateDegS, appliedPower);
    }
}
