package org.firstinspires.ftc.teamcode.config;

import com.bylazar.configurables.annotations.Configurable;

/**
 * Shooter (2 Yellow Jacket 6000 RPM sin hood): la distancia se controla con las RPM de cada motor.
 * Se ajusta en vivo desde Panels; los valores buenos se copian aquí.
 *
 * La TABLA de tiro (distancia -> RPM de cada motor) se llena con "Test 6: Tiro": desde cada
 * distancia se buscan las RPM que meten la pelota y se anotan. Los valores de abajo son un punto
 * de partida razonable, no medidos.
 */
@Configurable
public class ShooterConstants {

    // ---------- Control de velocidad (por motor) ----------
    /*
     * Feedforward por motor, medido con "Test 7" → Options (2026-11-19, batería 12.3 V):
     *   izquierdo: 1410 RPM a 0.35, 3314 RPM a 0.70 → máximo ~4950 RPM
     *   derecho:    870 RPM a 0.35, 2390 RPM a 0.70 → máximo ~3700 RPM (tiene más fricción)
     */
    /** Potencia por RPM a 12 V. */
    public static double KV_LEFT = 0.000189;
    public static double KV_RIGHT = 0.000237;
    /** Potencia mínima para vencer la fricción. */
    public static double KS_LEFT = 0.093;
    public static double KS_RIGHT = 0.154;
    /** Corrección proporcional por cada RPM de error. */
    public static double KP = 0.0006;
    /** Corrección integral: potencia por (RPM de error × segundo). Quita el error que deja KP solo. */
    public static double KI = 0.0008;   // antes 0.0005: llega más rápido a las RPM exactas
    /** La integral solo acumula si el error es menor a esto (evita pasarse al arrancar). */
    public static double INTEGRAL_ZONE_RPM = 600;
    /** Máximo que puede aportar la integral (potencia). */
    public static double INTEGRAL_MAX_POWER = 0.3;
    /** Voltaje con el que se calcula KV. Con la batería más baja, la potencia sube para compensar. */
    public static double NOMINAL_VOLTAGE = 12.0;
    /** RPM máximas que se le piden al shooter. */
    public static double MAX_RPM = 5800;

    // ---------- Listo para disparar ----------
    /** El shooter está listo si los dos motores están a menos de esto de su objetivo... */
    public static double READY_TOLERANCE_RPM = 50;   // 2026-11-27: menos tolerante para abrir el tope (antes 75, 150, 100)
    /**
     * Suavizado de las RPM para decidir si está listo (0 a 1; más bajo = más suave). 2026-11-27: el
     * log mostró que la lectura brinca en pasos de ~43 RPM y solo 35 % del tiempo quedaba dentro de
     * ±75 aunque el promedio estaba en el objetivo: tardaba mucho en declararse LISTO.
     */
    public static double READY_RPM_FILTER = 0.3;
    /** ...durante al menos este tiempo seguido. */
    public static double READY_TIME_S = 0.10;

    /**
     * Ráfaga: el tope ABRE solo cuando el shooter llegó a sus RPM (±READY_TOLERANCE_RPM) y, ya
     * abierto, NO se cierra hasta que pase este tiempo, aunque las RPM bajen o se suelte el
     * gatillo: así salen las 4 pelotas sin que el tope les corte la trayectoria. Pasado este
     * tiempo, se cierra al soltar el disparo. Medir cuánto tardan en salir las 4 y dejar un margen.
     */
    public static double FEED_BURST_S = 1.5;

    // ---------- Tabla de tiro ----------
    /** Distancias del eje de la torreta al objetivo, en pulgadas, de menor a mayor. */
    // MEDIDA con Test 6 (2026-11-26), de 41 a 66 in (el de 76 in se quitó a pedido). El punto de
    // 45 in se guardó dos veces igual (se deja uno). Fuera de la tabla, RPM del extremo más cercano.
    public static double[] TABLE_DISTANCE_IN = {41, 43, 44, 45, 51, 53, 55, 66};
    public static double[] TABLE_RPM_LEFT    = {2900, 2900, 2800, 2800, 2700, 2800, 2850, 2900};
    public static double[] TABLE_RPM_RIGHT   = {2700, 2700, 2650, 2650, 2700, 2750, 2650, 2750};

    /** Tiempo de vuelo de la pelota según la distancia (para disparar en movimiento). */
    public static double[] TOF_DISTANCE_IN = {36, 156};
    public static double[] TOF_SECONDS     = {0.40, 0.80};

    /** Ajuste en vivo de RPM del operador (bumpers): tamaño de cada paso. */
    public static double RPM_TRIM_STEP = 50;
    /** Límite del ajuste en vivo. */
    public static double RPM_TRIM_MAX = 600;

    // ---------- Modo manual (sin visión) ----------
    /**
     * TIRO SEGURO (Share en el TeleOp, 2026-11-26): caso extremo sin tracking. La torreta va a
     * TurretConstants.SAFE_TURRET_DEG y se queda ahí; el shooter usa las RPM de la tabla para esta
     * distancia (la más lejana desde la posición segura).
     */
    public static double SAFE_DISTANCE_IN = 52;

    /** Distancias de los 3 presets del operador: cerca, medio, lejos. */
    public static double[] MANUAL_PRESET_DISTANCE_IN = {48, 84, 120};

    /**
     * Ralentí: RPM con objetivo a la vista pero sin apretar R2. Ahorra batería y hace que suba
     * rápido a las RPM del tiro al apretar.
     */
    public static double IDLE_RPM = 1500;

    /** RPM mientras el operador mantiene el shooter "preparado" sin objetivo. */
    public static double PREPARE_RPM = 2800;
}
