package org.firstinspires.ftc.teamcode.config;

/**
 * Constantes de la torreta: 2 Axon MINI MK2 en modo continuo (CR) sobre el mismo eje. El 4.º cable
 * de cada servo va a un puerto analógico, así que hay dos encoders que deben coincidir.
 *
 * Convención de ángulos (la que se ve en pantalla y usa todo el código):
 *   0° = la torreta apunta al FRENTE del robot (la flower).
 *   Positivo = antihorario visto desde arriba (como el Pinpoint).
 *   Home (la marca física donde se calibra) = +90°: la torreta apunta al costado izquierdo.
 * Los encoders y el Test 5 cuentan "desde home"; Turret le suma HOME_DEG.
 *
 * Los valores marcados "MEDIR" se obtienen con el OpMode "Test 5: Torreta" y se copian aquí.
 */
public final class TurretConfig {
    private TurretConfig() {}

    // ---------- Medido con la calibración automática del Test 5 (2026-11-19) ----------
    /** true si turretLeft gira la torreta en horario con potencia positiva. */
    public static final boolean LEFT_REVERSED = false;
    /** true si turretRight gira la torreta en horario con potencia positiva. */
    public static final boolean RIGHT_REVERSED = false;

    // ---------- Encoder de turretLeft ----------
    /** true si al girar la torreta en antihorario el ángulo de este encoder BAJA. */
    public static final boolean LEFT_ENCODER_REVERSED = false;
    /** Voltaje mínimo y máximo en una vuelta completa del servo. */
    public static final double LEFT_ENCODER_V_MIN = 0.024;   // Test 5 L1, 2026-11-24 (servos re-montados)
    public static final double LEFT_ENCODER_V_MAX = 3.208;
    /**
     * Voltaje con la torreta en home. Negativo = sin medir: se usa la posición al presionar INIT.
     * Medido 2026-11-21 (noche) en el home VERDADERO: apuntando a la izquierda Y con la cadena
     * portacables al inicio (desde ahí puede dar la vuelta completa hacia atrás). El 0.185 V de la
     * tarde se midió apuntando a la izquierda pero a UNA VUELTA de home (450°, cadena enrollada):
     * una vuelta de torreta = 2.68 vueltas de servo, así que el voltaje en la misma dirección cambia.
     */
    public static final double LEFT_HOME_VOLTAGE = 2.076;   // 2026-11-24, servos re-montados (antes 2.330)

    // ---------- Encoder de turretRight ----------
    public static final boolean RIGHT_ENCODER_REVERSED = false;
    public static final double RIGHT_ENCODER_V_MIN = 0.034;   // Test 5 L1, 2026-11-24
    public static final double RIGHT_ENCODER_V_MAX = 3.229;
    public static final double RIGHT_HOME_VOLTAGE = 0.859;   // 2026-11-24, servos re-montados (antes 2.879; el derecho quedó 60° desfasado del izquierdo)

    /*
     * Al encender, cada encoder solo distingue una vuelta del servo = 360° / GEAR_RATIO de torreta
     * (unos 128°). Por eso la torreta debe arrancar a menos de ~64° de home: dentro de eso, el
     * ángulo sale exacto; fuera, sale una vuelta de servo equivocado.
     */

    /** Si los dos encoders difieren más que esto (grados de torreta), algo anda mal. */
    public static final double ENCODER_MISMATCH_DEG = 5.0;

    // ---------- Mecánica ----------
    /**
     * Vueltas del servo por cada vuelta de la torreta. Medido en el robot (2026-11-19):
     *   - con 2.0, la pantalla marcaba 127° con 90° reales → ~2.82;
     *   - con 2.82, en el recorrido completo la pantalla marcaba ~350° con 360° reales → 2.742;
     *   - con 2.742, el ajuste de vuelta completa del Test 5 (D-pad ↑) marcó 352° en una vuelta
     *     exacta de home a home → 2.742 × 352 / 360 = 2.681. Es la medición más precisa.
     * Si se cuentan los dientes (dientes de la torreta ÷ dientes del servo), poner ese valor exacto.
     */
    public static double GEAR_RATIO = 2.681;   // no es final: el Test 5 la ajusta en vivo (D-pad ↑)

    // ---------- Referencia ----------
    /** Dónde queda home respecto al frente del robot: 90° = apunta al costado izquierdo. */
    public static final double HOME_DEG = 90.0;

    /**
     * true: al dar INIT, la torreta toma su posición como el ángulo de inicio (90° = home, o el
     * ángulo guardado por el autónomo). Así, si un engrane se recorre entre partidos, cada partido
     * empieza bien. Requisito: la torreta DEBE estar en home al dar INIT.
     * Los voltajes de home solo se usan para avisar si la diferencia es grande.
     * false: se usan los voltajes de home (como el Test 5).
     */
    public static final boolean HOME_AT_INIT = true;
    /**
     * Si al iniciar la calibración difiere más que esto (después de decidir si la torreta está en
     * home o a una vuelta de home), la pantalla de INIT avisa.
     */
    public static final double INIT_CORRECTION_WARN_DEG = 10.0;

    // ---------- Límites de giro (con la cadena portacables) ----------
    // 2026-11-24 (usuario, desde HOME): 25° horario y 360° antihorario. Medido en Test 5: tope
    // horario ~27° desde home; antihorario estimado ~339° (289° + "aguanta 50° más"): confirmar.
    /** Límite horario: 25° desde home (65° desde el frente). */
    public static final double MIN_FROM_HOME_DEG = -25.0;
    /** Límite antihorario: 360° desde home (450° desde el frente). */
    public static final double MAX_FROM_HOME_DEG = 360.0;
    /** Los mismos límites desde el frente del robot: 65° y 450°. */
    public static final double MIN_DEG = HOME_DEG + MIN_FROM_HOME_DEG;
    public static final double MAX_DEG = HOME_DEG + MAX_FROM_HOME_DEG;
    /**
     * Encoder sin señal (2026-11-26, visto en el log): el 4.º cable da ~0 V cuando se suelta o el
     * servo deja de recibir pulso. Debajo de este voltaje durante ENCODER_DEAD_S, ese encoder se
     * deja de usar y la torreta sigue con el otro; cuando vuelve, se re-sincroniza con el bueno.
     */
    public static final double ENCODER_DEAD_V = 0.05;
    public static final double ENCODER_DEAD_S = 0.06;
    /** Tiempo con señal buena antes de volver a usar un encoder que se había caído. */
    public static final double ENCODER_RECOVER_S = 0.3;

    /** Margen antes de cada límite en el que se corta la potencia. */
    public static final double LIMIT_MARGIN_DEG = 5.0;

    // ---------- Señal PWM de los Axon en modo continuo ----------
    /** 1050 µs = máxima velocidad hacia un lado, 1500 = detenido, 1950 = máxima hacia el otro. */
    public static final double CR_PWM_MIN_US = 1050;
    public static final double CR_PWM_MAX_US = 1950;
}
