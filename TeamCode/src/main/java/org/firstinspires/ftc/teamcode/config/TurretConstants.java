package org.firstinspires.ftc.teamcode.config;

import com.bylazar.configurables.annotations.Configurable;

/**
 * Control de la torreta (PID + feedforward). Lo mecánico y lo medido con "Test 5" está en
 * TurretConfig; aquí solo lo que se afina en vivo desde Panels.
 *
 * Potencia positiva = antihorario. Ángulos en grados de torreta desde el FRENTE del robot
 * (0° = hacia la flower, home = 90°).
 */
@Configurable
public class TurretConstants {
    /** Potencia por grado de error. */
    public static double KP = 0.012;   // 2026-11-21: con 0.02-0.03 se pasaba; la fuerza va en KS y MAX_POWER
    /** Potencia por grado/segundo de error (frena el sobretiro). */
    public static double KD = 0.0005;
    /** Potencia mínima para que la torreta se mueva (fricción). */
    public static double KS = 0.17;  // 0.12 → 0.2 (le costaba avanzar) → 0.17 (2026-11-27: oscilaba ±3° en el objetivo)
    /** Potencia por grado/segundo que se necesita (feedforward de velocidad). */
    public static double KV = 1.0 / 300.0;
    /** Con menos error que esto no se aplica KS (evita vibrar en el objetivo). */
    public static double DEADBAND_DEG = 2.0;   // 0.4 → 1.0 → 2.0 (2026-11-27): dentro de ±2° no empuja, deja de oscilar

    // ---------- Recuperación automática (decidido 2026-11-21: sin D-pad) ----------
    /**
     * Si la torreta ya apunta a donde la memoria dice que está la CELL y aun así la cámara no ve
     * ningún tag durante RECOVER_AFTER_S, la memoria está mal: busca CERCA de ese punto, en zigzag
     * que se va abriendo (RECOVER_OFFSETS_DEG), deteniéndose RECOVER_DWELL_S en cada paso para que
     * la cámara tome fotos nítidas. En cuanto ve un tag, la cámara corrige la memoria y se acaba.
     * Sin memoria (nunca la ha visto), hace lo mismo alrededor de donde está la torreta.
     * No busca mientras se dispara ni si la CELL está más lejos que RECOVER_MAX_RANGE_IN.
     */
    public static boolean RECOVER_ENABLED = false;   // 2026-11-25: apagado; se confía en el Pinpoint y el piloto busca con R3
    public static double RECOVER_AFTER_S = 0.75;
    /** Si la torreta ni siquiera logra llegar a la memoria, busca de todos modos después de esto. */
    public static double RECOVER_AFTER_STUCK_S = 2.0;
    public static double RECOVER_DWELL_S = 0.2;
    /**
     * Velocidad del barrido de recuperación (°/s): el objetivo avanza a esta velocidad hacia cada
     * paso del zigzag, en lugar de brincar. Más lento = la cámara alcanza a ver los tags al pasar.
     * 2026-11-25: el barrido iba demasiado rápido.
     */
    public static double RECOVER_RATE_DEG_S = 90;
    /** Si un paso no se alcanza en este tiempo DESPUÉS de que el objetivo llegó a él (atorada), pasa al siguiente. */
    public static double RECOVER_STEP_TIMEOUT_S = 1.5;
    public static double RECOVER_MAX_RANGE_IN = 150;
    /** Pasos del zigzag, en grados respecto al punto de la memoria. */
    public static double[] RECOVER_OFFSETS_DEG = {20, -20, 40, -40, 65, -65, 95, -95, 130, -130, 180};

    // ---------- Búsqueda (cuando no ve la CELL) ----------
    /**
     * false (decidido 2026-11-21): sin tag a la vista, la torreta apunta con la memoria del
     * Pinpoint todo el tiempo, sin barrer; la cámara actualiza esa memoria cada vez que ve la CELL.
     * Sin memoria (nunca la ha visto), se queda quieta: el piloto la acerca con el D-pad.
     * true: después de ODOM_TRUST_S (con memoria) o SEARCH_AFTER_S (sin memoria) barre el rango.
     */
    public static boolean SEARCH_ENABLED = false;
    /** Sin ver tags este tiempo y sin ningún objetivo al cual ir, la torreta empieza a buscar. */
    public static double SEARCH_AFTER_S = 1.0;
    /**
     * Sin ver la CELL, se apunta con la memoria del Pinpoint a lo más este tiempo; después busca.
     * (Si la memoria fuera buena, apuntando ahí la cámara ya la estaría viendo.)
     */
    public static double ODOM_TRUST_S = 2.0;
    /** Potencia de búsqueda (fracción de la potencia manual máxima). */
    public static double SEARCH_POWER = 0.7;   // antes 0.5
    /** La búsqueda barre entre estos ángulos (dentro de los límites de la cadena). */
    public static double SEARCH_MIN_DEG = 80;    // 15° antes del límite horario (65° desde el frente)
    public static double SEARCH_MAX_DEG = 435;   // 15° antes del límite antihorario (450° desde el frente)
    /** Potencia máxima en automático. */
    public static double MAX_POWER = 1.0;   // antes 0.9

    /** En el objetivo: error menor a esto... */
    public static double ON_TARGET_DEG = 2.0;
    /** ...y moviéndose más lento que esto. */
    public static double ON_TARGET_RATE_DEG_S = 30;

    /** Cerca de un límite (a menos de esto), la potencia hacia el límite se reduce. */
    public static double SLOW_ZONE_DEG = 15;
    /**
     * Autónomo: la torreta no apunta a menos de esto de un límite (ahí la zona lenta casi no la mueve);
     * lo que falte lo gira el chasis.
     */
    public static double AUTO_LIMIT_KEEPOUT_DEG = 8;
    /** TIRO SEGURO (Share): ángulo fijo de la torreta desde el frente del robot (0 = hacia la flower). */
    public static double SAFE_TURRET_DEG = 0;

    // ---------- Manual con el D-pad (mueve el objetivo, no la potencia) ----------
    /** Un toque del D-pad mueve la torreta esto. */
    public static double MANUAL_TAP_DEG = 3;
    /** Mantenido más de esto... */
    public static double MANUAL_REPEAT_DELAY_S = 0.25;
    /** ...se mueve a esta velocidad. Al soltar se queda donde quedó. */
    public static double MANUAL_RATE_DEG_S = 90;

    /** Potencia máxima con el stick (control manual). */
    public static double MANUAL_MAX_POWER = 0.7;

    /** Cuánto se adelanta el objetivo para compensar el retraso de la torreta. */
    public static double LEAD_TIME_S = 0.04;

    // ---------- Detección de fallas (solo avisan; nunca cortan la potencia) ----------
    /** Con al menos esta potencia y sin moverse STALL_DEG en STALL_TIME_S: aviso de atorada. */
    public static double STALL_POWER = 0.35;
    public static double STALL_TIME_S = 0.5;
    public static double STALL_DEG = 1.5;
    /**
     * Aviso de dirección: con al menos esta potencia, la torreta va al revés a más de esta
     * velocidad durante este tiempo seguido (un frenado por inercia dura menos y no cuenta). El
     * aviso se borra solo después de WRONG_DIRECTION_RETRY_S sin repetirse.
     */
    public static double WRONG_DIRECTION_POWER = 0.3;
    public static double WRONG_DIRECTION_RATE_DEG_S = 40;
    public static double WRONG_DIRECTION_TIME_S = 0.4;
    public static double WRONG_DIRECTION_RETRY_S = 2.0;
    /** Los dos encoders deben diferir más que ENCODER_MISMATCH_DEG este tiempo para marcar falla. */
    public static double MISMATCH_PERSIST_S = 0.3;
}
